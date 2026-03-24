#include "uart_comm.h"
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "mqtt_modbus.h" // содержит определения RS485_DE_RE_PIN и UART_PORT_NUM, rs485_mode
#include "web_server.h"

static const char *TAG = "UART_COMM";

#define UART_TX_QUEUE_LEN 12

typedef struct {
    size_t len;
    uint8_t *data;
    uint32_t id; // unique id for this tx
} uart_tx_item_t;

static QueueHandle_t uart_tx_queue = NULL;
static uint32_t uart_tx_seq = 1;
static uint32_t uart_last_tx_id = 0;
static int current_baud = 9600; // cached baud

// Timing multipliers (character times) - tunable
#define PRE_CHAR_MULT 2
#define POST_CHAR_MULT 6

// Task and timer handles for non-blocking DE timing
static TaskHandle_t uart_tx_task_handle = NULL;
static esp_timer_handle_t uart_pre_timer = NULL;
static esp_timer_handle_t uart_post_timer = NULL;

// Флаг, указывающий что TX в процессе (DE=1 и передача идёт)
static volatile bool uart_tx_active = false;

static inline void uart_comm_set_tx_active(bool active)
{
    uart_tx_active = active;
}

static void uart_delay_timer_cb(void *arg)
{
    (void)arg;
    if (uart_tx_task_handle) {
        xTaskNotifyGive(uart_tx_task_handle);
    }
}

static void uart_tx_task(void *pvParameters)
{
    uart_tx_item_t item;

    while (1) {
        if (xQueueReceive(uart_tx_queue, &item, portMAX_DELAY) == pdTRUE) {
            if (item.len == 0 || item.data == NULL) {
                // ignore
                free(item.data);
                continue;
            }

            // Update last tx id
            uart_last_tx_id = item.id;

            ESP_LOGI(TAG, "UART TX[id=%u]: %d bytes, RS485=%s", item.id, item.len, rs485_mode ? "ON" : "OFF");
            ESP_LOG_BUFFER_HEXDUMP(TAG, item.data, item.len, ESP_LOG_INFO);

            // Короткий inline hex (первые 32 байта)
            char tx_hex[128] = {0};
            int tx_show = item.len > 32 ? 32 : item.len;
            for (int t = 0; t < tx_show; t++) {
                snprintf(tx_hex + t * 3, 4, "%02X ", item.data[t]);
            }
            ESP_LOGI(TAG, "UART TX (id=%u first %d): %s%s", item.id, tx_show, tx_hex, item.len > tx_show ? "..." : "");

            // Получаем и кешируем текущую скорость (один раз выгодно)
            uint32_t baud = 0;
            uart_get_baudrate(UART_PORT_NUM, &baud);
            if (baud > 0) current_baud = (int)baud;

            // Если режим RS485 - очистим вход и включим DE
            if (rs485_mode) {
                // Отключаем приёмы/прерывания и очищаем входной буфер UART, чтобы не принять наше эхо
                uart_disable_rx_intr(UART_PORT_NUM);
                uart_flush_input(UART_PORT_NUM);
                ESP_LOGI(TAG, "RX disabled and flushed before DE assert (id=%u)", item.id);

                // Отмечаем, что передача начинается, чтобы другие задачи не переключали DE
                uart_comm_set_tx_active(true);

                gpio_set_level(RS485_DE_RE_PIN, 1);
                ESP_LOGI(TAG, "DE GPIO after assert: %d (id=%u)", gpio_get_level(RS485_DE_RE_PIN), item.id);
                uint64_t t_before = esp_timer_get_time();

                // Время одного символа в микросекундах (10 бит)
                int char_us = (int)((10ULL * 1000000ULL) / (current_baud > 0 ? current_baud : 9600));
                if (char_us < 100) char_us = 1000; // safety floor

                uint64_t pre_us = (uint64_t)PRE_CHAR_MULT * (uint64_t)char_us;

                if (uart_pre_timer != NULL) {
                    // Запускаем одинарный таймер; по срабатыванию он пришлёт уведомление задаче
                    esp_err_t r = esp_timer_start_once(uart_pre_timer, pre_us);
                    if (r == ESP_OK) {
                        // Ждём уведомления от таймера (не блокируем CPU)
                        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                    } else {
                        // Если таймер не доступен, fallback на vTaskDelay (мс)
                        vTaskDelay(pdMS_TO_TICKS((pre_us + 999) / 1000));
                    }
                } else {
                    vTaskDelay(pdMS_TO_TICKS((pre_us + 999) / 1000));
                }

                uint64_t t_after = esp_timer_get_time();
                ESP_LOGI(TAG, "DE asserted id=%u baud=%d char_us=%d pre_us=%llu t0=%llu t1=%llu", item.id, current_baud, char_us, pre_us, t_before, t_after);
            }

            ESP_LOGI(TAG, "DE level before write: %d (id=%u)", gpio_get_level(RS485_DE_RE_PIN), item.id);
            // Если DE по какой-то причине не поднят — повторно установим и подождём символное время
            if (gpio_get_level(RS485_DE_RE_PIN) == 0) {
                ESP_LOGW(TAG, "DE not set before write, re-asserting (id=%u)", item.id);
                gpio_set_level(RS485_DE_RE_PIN, 1);
                if (uart_pre_timer != NULL) {
                    // дождёмся одного char_us, чтобы трансивер успел переключиться
                    uint64_t char_us = (uint64_t)((10ULL * 1000000ULL) / (current_baud > 0 ? current_baud : 9600));
                    if (char_us < 100) char_us = 1000;
                    esp_err_t r = esp_timer_start_once(uart_pre_timer, char_us);
                    if (r == ESP_OK) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                    else vTaskDelay(pdMS_TO_TICKS((char_us + 999) / 1000));
                } else {
                    vTaskDelay(pdMS_TO_TICKS(1));
                }
                ESP_LOGI(TAG, "DE re-asserted before write: %d (id=%u)", gpio_get_level(RS485_DE_RE_PIN), item.id);
            }

            // Дополнительная диагностика: покажем адрес буфера и простую контрольную сумму
            uint32_t checksum = 0;
            for (size_t ci = 0; ci < item.len; ci++) checksum += item.data[ci];
            ESP_LOGI(TAG, "TX buffer ptr=%p len=%d checksum=0x%08X (id=%u)", item.data, item.len, checksum, item.id);

            int written = uart_write_bytes(UART_PORT_NUM, (const char *)item.data, item.len);
            ESP_LOGI(TAG, "uart_write_bytes returned: %d (id=%u)", written, item.id);
            if (written != (int)item.len) {
                ESP_LOGW(TAG, "uart_write_bytes wrote %d of %d bytes (id=%u)", written, (int)item.len, item.id);
            }

            // Логируем отправленные байты в веб-монитор
            web_uart_log_add("TX", item.data, item.len);

            // Дожидаемся пока все данные уйдут из UART
            TickType_t timeout = pdMS_TO_TICKS(200 + item.len * 5);
            uart_wait_tx_done(UART_PORT_NUM, timeout);
            ESP_LOGI(TAG, "DE level after tx done: %d (id=%u)", gpio_get_level(RS485_DE_RE_PIN), item.id);

            if (rs485_mode) {
                // Подождём несколько символов времени (таймер + уведомление) перед снятием DE
                int char_us = (int)((10ULL * 1000000ULL) / (current_baud > 0 ? current_baud : 9600));
                if (char_us < 100) char_us = 1000;
                // Убедимся, что пост-задержка покрывает передачу всех байт + запас (POST_CHAR_MULT символов)
                uint64_t post_us = ((uint64_t)item.len + (uint64_t)POST_CHAR_MULT) * (uint64_t)char_us;
                ESP_LOGI(TAG, "Post-delay calc: len=%d char_us=%d post_us=%llu (len+POST_MULT=%d)", item.len, char_us, post_us, POST_CHAR_MULT);

                if (uart_post_timer != NULL) {
                    esp_err_t r = esp_timer_start_once(uart_post_timer, post_us);
                    if (r == ESP_OK) {
                        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                        // Гарантируем, что DE снят только после таймера
                        gpio_set_level(RS485_DE_RE_PIN, 0);
                    } else {
                        vTaskDelay(pdMS_TO_TICKS((post_us + 999) / 1000));
                        gpio_set_level(RS485_DE_RE_PIN, 0);
                    }
                } else {
                    vTaskDelay(pdMS_TO_TICKS((post_us + 999) / 1000));
                    gpio_set_level(RS485_DE_RE_PIN, 0);
                }

                // Сброс входного буфера ОСЛЕ снятия DE, чтобы отбросить возможное эхо, принятые во время передачи
                uart_flush_input(UART_PORT_NUM);

                uart_enable_rx_intr(UART_PORT_NUM);
                ESP_LOGI(TAG, "RX re-enabled after DE release (id=%u)", item.id);
                uart_comm_set_tx_active(false);
                ESP_LOGI(TAG, "DE GPIO after release: %d (id=%u)", gpio_get_level(RS485_DE_RE_PIN), item.id);
                uint64_t t_rel = esp_timer_get_time();
                ESP_LOGI(TAG, "DE released id=%u post_us=%llu t_rel=%llu", item.id, post_us, t_rel);
            }

            ESP_LOGD(TAG, "uart_tx_task[id=%u]: sent %d bytes", item.id, written);

            free(item.data);
        }
    }
}

// Возвращает true если сейчас идёт передача (для координации с задачей чтения)
bool uart_comm_is_tx_active(void)
{
    return uart_tx_active;
}

bool uart_comm_init(void)
{
    if (uart_tx_queue != NULL) return true;

    uart_tx_queue = xQueueCreate(UART_TX_QUEUE_LEN, sizeof(uart_tx_item_t));
    if (uart_tx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create UART TX queue");
        return false;
    }

    if (xTaskCreate(uart_tx_task, "uart_tx", 3072, NULL, 6, &uart_tx_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create uart_tx task");
        vQueueDelete(uart_tx_queue);
        uart_tx_queue = NULL;
        return false;
    }

    // Create high-resolution one-shot timers for pre/post DE delays
    esp_timer_create_args_t pre_args = {
        .callback = &uart_delay_timer_cb,
        .arg = NULL,
        .name = "uart_pre_delay"
    };
    esp_err_t res = esp_timer_create(&pre_args, &uart_pre_timer);
    if (res != ESP_OK) {
        ESP_LOGW(TAG, "Failed to create pre-delay timer: %d", res);
        uart_pre_timer = NULL;
    }
    esp_timer_create_args_t post_args = {
        .callback = &uart_delay_timer_cb,
        .arg = NULL,
        .name = "uart_post_delay"
    };
    res = esp_timer_create(&post_args, &uart_post_timer);
    if (res != ESP_OK) {
        ESP_LOGW(TAG, "Failed to create post-delay timer: %d", res);
        uart_post_timer = NULL;
    }

    // Cache current baud if possible
    uint32_t baud = 0;
    if (uart_get_baudrate(UART_PORT_NUM, &baud) == ESP_OK && baud > 0) {
        current_baud = (int)baud;
    }

    ESP_LOGI(TAG, "UART comm initialized (queue len=%d, baud=%d)", UART_TX_QUEUE_LEN, current_baud);

    return true;
}

uint32_t uart_comm_get_last_tx_id(void)
{
    return uart_last_tx_id;
}

bool uart_send_data(const uint8_t *data, size_t len, TickType_t wait_ticks, uint32_t *out_id)
{
    if (data == NULL || len == 0) return false;
    if (uart_tx_queue == NULL) return false;

    uart_tx_item_t item;
    item.len = len;
    item.data = malloc(len);
    if (item.data == NULL) {
        ESP_LOGE(TAG, "uart_send_data: malloc failed for %d bytes", len);
        return false;
    }
    memcpy(item.data, data, len);

    // Assign a unique id
    taskENTER_CRITICAL(NULL);
    item.id = uart_tx_seq++;
    taskEXIT_CRITICAL(NULL);

    if (out_id) *out_id = item.id;

    BaseType_t ok = xQueueSend(uart_tx_queue, &item, wait_ticks);
    if (ok != pdTRUE) {
        ESP_LOGW(TAG, "uart_send_data: queue full, dropping %d bytes (id=%u)", len, item.id);
        free(item.data);
        return false;
    }

    ESP_LOGD(TAG, "uart_send_data: enqueued id=%u len=%d", item.id, len);

    return true;
}

// Прочитать доступные данные из UART
size_t uart_read_data(uint8_t *buf, size_t max_len)
{
    if (buf == NULL || max_len == 0) return 0;
    
    // Неблокирующее чтение из UART
    size_t len = uart_read_bytes(UART_PORT_NUM, buf, max_len, 0);
    
    if (len > 0) {
        ESP_LOGD(TAG, "UART RX: %d bytes", len);
        ESP_LOG_BUFFER_HEXDUMP(TAG, buf, len, ESP_LOG_DEBUG);
    }
    
    return len;
}
