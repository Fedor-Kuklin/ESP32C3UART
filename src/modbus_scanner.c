#include "modbus_scanner.h"
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "uart_comm.h"
#include "web_server.h"
#include "freertos/semphr.h"

static const char *TAG = "ModbusScanner";

// Внутренние структуры
#define MAX_FOUND_DEVICES 247
#define UART_PORT UART_NUM_0

typedef struct {
    modbus_device_t devices[MAX_FOUND_DEVICES];
    int count;
    bool scanning;
    uint8_t progress;
} scanner_state_t;

static scanner_state_t g_scanner = {
    .count = 0,
    .scanning = false,
    .progress = 0
};

// Internal task state for async scanner
static modbus_scanner_config_t s_task_config;
static char s_task_parity[16];
static TaskHandle_t s_scanner_task = NULL;
static SemaphoreHandle_t s_scanner_lock = NULL;

// Вычисление CRC16 для Modbus RTU
static uint16_t modbus_crc16(const uint8_t *buf, int len)
{
    uint16_t crc = 0xFFFF;
    
    for (int pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)buf[pos];
        
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    
    return crc;
}

// Построение Modbus RTU запроса для чтения (функции 1-4)
static int modbus_build_read_request(uint8_t *request, 
                                     uint8_t address,
                                     uint8_t function,
                                     uint16_t start_addr,
                                     uint16_t quantity)
{
    // Формат: [ADDRESS][FUNCTION][START_H][START_L][QTY_H][QTY_L][CRC_L][CRC_H]
    request[0] = address;
    request[1] = function;
    request[2] = (start_addr >> 8) & 0xFF;
    request[3] = start_addr & 0xFF;
    request[4] = (quantity >> 8) & 0xFF;
    request[5] = quantity & 0xFF;
    
    // Вычисляем CRC16
    uint16_t crc = modbus_crc16(request, 6);
    request[6] = crc & 0xFF;        // CRC low byte
    request[7] = (crc >> 8) & 0xFF; // CRC high byte
    
    return 8; // Размер запроса
}

// Проверка Modbus RTU ответа
static bool modbus_check_response(const uint8_t *response, int len,
                                   uint8_t expected_address,
                                   uint8_t expected_function)
{
    if (len < 5) return false;
    
    // Проверяем адрес и функцию
    if (response[0] != expected_address) return false;
    if (response[1] != expected_function) {
        // Если функция с установленным старшим битом - это ошибка ответа
        if (response[1] == (expected_function | 0x80)) {
            return false; // Ошибка Modbus
        }
        return false;
    }
    
    // Проверяем CRC
    uint16_t received_crc = response[len-2] | (response[len-1] << 8);
    uint16_t calculated_crc = modbus_crc16(response, len - 2);
    
    if (received_crc != calculated_crc) {
        ESP_LOGD(TAG, "CRC mismatch: got 0x%04X, expected 0x%04X", 
                 received_crc, calculated_crc);
        return false;
    }
    
    return true;
}

// Отправить Modbus запрос и получить ответ с таймаутом
static bool modbus_send_and_receive(uint8_t address,
                                    uint8_t function,
                                    uint16_t timeout_ms,
                                    uint32_t *response_time_ms)
{
    // Строим запрос на чтение 1 регистра
    uint8_t request[8];
    int req_len = modbus_build_read_request(request, address, function, 0, 1);
    
    // Отправляем запрос
    uint32_t tx_id = 0;
    if (!uart_send_data(request, req_len, pdMS_TO_TICKS(100), &tx_id)) {
        ESP_LOGD(TAG, "Failed to send request to address %d", address);
        return false;
    }
    ESP_LOGI(TAG, "Enqueued request to addr %d (tx_id=%u)", address, tx_id);

    // Wait for TX to start (task picked our item) and then finish (DE released)
    uint64_t wait_start = esp_timer_get_time();
    uint64_t wait_timeout_us = (uint64_t)timeout_ms * 1000ULL;
    // wait for uart_tx_task to pick up our tx (last_tx_id == tx_id)
    while ((esp_timer_get_time() - wait_start) < wait_timeout_us) {
        if (uart_comm_get_last_tx_id() == tx_id) break;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    ESP_LOGD(TAG, "TX started check for addr %d tx_id=%u last_tx_id=%u", address, tx_id, uart_comm_get_last_tx_id());

    // wait until transmission and DE release complete
    uint64_t tx_wait_start = esp_timer_get_time();
    while ((esp_timer_get_time() - tx_wait_start) < wait_timeout_us) {
        if (!uart_comm_is_tx_active()) break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    ESP_LOGD(TAG, "TX finished check for addr %d tx_id=%u active=%d", address, tx_id, uart_comm_is_tx_active());

    // Ждём ответ с таймаутом (начинаем после того как DE снят)
    uint64_t start_time = esp_timer_get_time();
    uint8_t response[256];
    int response_len = 0;
    
    while ((esp_timer_get_time() - start_time) < (timeout_ms * 1000ULL)) {
        size_t available = uart_read_data(response + response_len,
                                         sizeof(response) - response_len);

        if (available > 0) {
            response_len += available;
            ESP_LOGI(TAG, "Received %zu bytes (total %d) for addr %d", available, response_len, address);
            ESP_LOG_BUFFER_HEXDUMP(TAG, response + response_len - available, available, ESP_LOG_DEBUG);

            // Минимальный ответ Modbus RTU - 5 байт
            if (response_len >= 5) {
                if (modbus_check_response(response, response_len, address, function)) {
                    uint64_t end_time = esp_timer_get_time();
                    *response_time_ms = (uint32_t)((end_time - start_time) / 1000ULL);
                    ESP_LOGI(TAG, "Valid response from addr %d in %lu ms",
                            address, *response_time_ms);
                    return true;
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }

    ESP_LOGD(TAG, "No response from address %d", address);
    return false;
}

// Настройка параметров UART согласно конфигурации
static esp_err_t configure_uart_from_config(const modbus_scanner_config_t *config)
{
    // Определяем параметры паритета
    uart_parity_t parity = UART_PARITY_DISABLE;
    if (strcmp(config->parity, "even") == 0) {
        parity = UART_PARITY_EVEN;
    } else if (strcmp(config->parity, "odd") == 0) {
        parity = UART_PARITY_ODD;
    }
    
    // Определяем количество стоп-битов
    uart_stop_bits_t stop_bits = UART_STOP_BITS_1;
    if (config->stop_bits == 2) {
        stop_bits = UART_STOP_BITS_2;
    }
    
    // Определяем биты данных
    uart_word_length_t word_length = UART_DATA_8_BITS;
    if (config->data_bits == 7) {
        word_length = UART_DATA_7_BITS;
    }
    
    // Применяем конфигурацию
    esp_err_t ret = uart_set_word_length(UART_PORT, word_length);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set word length: %d", ret);
        return ret;
    }
    
    ret = uart_set_stop_bits(UART_PORT, stop_bits);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set stop bits: %d", ret);
        return ret;
    }
    
    ret = uart_set_parity(UART_PORT, parity);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set parity: %d", ret);
        return ret;
    }
    
    ret = uart_set_baudrate(UART_PORT, config->baudrate);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set baudrate: %d", ret);
        return ret;
    }
    
    ESP_LOGI(TAG, "UART configured: baud=%u data=%d parity=%s stop=%d",
            config->baudrate, config->data_bits, config->parity, config->stop_bits);
    
    return ESP_OK;
}

// Основная функция сканирования
int modbus_scanner_scan(const modbus_scanner_config_t *config,
                       modbus_device_t *found_devices)
{
    if (!config) {
        ESP_LOGE(TAG, "Invalid config");
        return 0;
    }
    
    // Запускаем только если не идёт другое сканирование
    if (g_scanner.scanning) {
        ESP_LOGW(TAG, "Scan already in progress");
        return 0;
    }
    
    // Сохраняем текущие параметры UART (для восстановления после сканирования)
    uint32_t old_baudrate = 0;
    uart_get_baudrate(UART_PORT, &old_baudrate);
    
    // Устанавливаем флаг сканирования
    g_scanner.scanning = true;
    g_scanner.count = 0;
    g_scanner.progress = 0;
    
    // Очищаем буфер результатов
    memset(g_scanner.devices, 0, sizeof(g_scanner.devices));
    
    ESP_LOGI(TAG, "Starting Modbus scan: addresses %d-%d, function %d, timeout %d ms",
            config->start_address, config->end_address, config->function_code, 
            config->timeout_ms);
    
    // Применяем новые параметры UART
    if (configure_uart_from_config(config) != ESP_OK) {
        g_scanner.scanning = false;
        return 0;
    }
    
    // Даём UART время на переконфигурирование
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Очищаем буфер UART
    uart_flush_input(UART_PORT);
    
    int found_count = 0;
    int total_addresses = config->end_address - config->start_address + 1;
    
    // Сканируем диапазон адресов
    for (uint8_t addr = config->start_address; addr <= config->end_address; addr++) {
        if (!g_scanner.scanning) {
            break; // Сканирование отменено
        }
        
        uint32_t response_time = 0;
        bool found = false;
        
        // Пытаемся несколько раз если нет ответа
        for (uint8_t attempt = 0; attempt < config->retries; attempt++) {
            if (modbus_send_and_receive(addr, config->function_code, 
                                       config->timeout_ms, &response_time)) {
                found = true;
                break;
            }
            
            // Небольшая задержка перед следующей попыткой
            if (attempt < config->retries - 1) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }
        
        if (found && found_count < MAX_FOUND_DEVICES) {
            // Сохраняем найденное устройство
            g_scanner.devices[found_count].address = addr;
            g_scanner.devices[found_count].function_code = config->function_code;
            g_scanner.devices[found_count].response_time = response_time;
            found_count++;
            g_scanner.count = found_count;
            
            ESP_LOGI(TAG, "Found device at address %d", addr);
        }
        
        // Обновляем прогресс
        int progress_val = (addr - config->start_address + 1) * 100 / total_addresses;
        g_scanner.progress = (uint8_t)progress_val;
        
        // Задержка между опросами устройств
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    
    // Попробуем восстановить реальные настройки порта из веб-слоя (g_port_settings).
    // Если не удалось — как fallback используем старую скорость и 8N1.
    uint32_t saved_baud = 0;
    int saved_data_bits = 8;
    char saved_parity[16] = {0};
    int saved_stop_bits = 1;
    bool saved_rtscts = false;

    if (web_get_port_settings(&saved_baud, &saved_data_bits, saved_parity, sizeof(saved_parity), &saved_stop_bits, &saved_rtscts)) {
        // Применяем
        uart_word_length_t wl = (saved_data_bits == 7) ? UART_DATA_7_BITS : UART_DATA_8_BITS;
        uart_set_word_length(UART_PORT, wl);

        uart_stop_bits_t sb = (saved_stop_bits == 2) ? UART_STOP_BITS_2 : UART_STOP_BITS_1;
        uart_set_stop_bits(UART_PORT, sb);

        uart_parity_t p = UART_PARITY_DISABLE;
        if (strcmp(saved_parity, "even") == 0) p = UART_PARITY_EVEN;
        else if (strcmp(saved_parity, "odd") == 0) p = UART_PARITY_ODD;
        uart_set_parity(UART_PORT, p);

        if (saved_baud > 0) uart_set_baudrate(UART_PORT, saved_baud);

        ESP_LOGI(TAG, "UART restored from web settings: baud=%u data=%d parity=%s stop=%d", saved_baud, saved_data_bits, saved_parity, saved_stop_bits);
    } else {
        if (old_baudrate > 0) {
            uart_set_baudrate(UART_PORT, old_baudrate);
        }
        uart_set_word_length(UART_PORT, UART_DATA_8_BITS);
        uart_set_stop_bits(UART_PORT, UART_STOP_BITS_1);
        uart_set_parity(UART_PORT, UART_PARITY_DISABLE);
        ESP_LOGI(TAG, "UART restored fallback: baud=%u data=8 parity=none stop=1", old_baudrate);
    }

    // Очищаем буфер UART
    uart_flush_input(UART_PORT);
    
    // Копируем результаты в выходной буфер если предоставлен
    if (found_devices && found_count > 0) {
        int copy_count = found_count < 247 ? found_count : 247;
        memcpy(found_devices, g_scanner.devices, copy_count * sizeof(modbus_device_t));
    }
    
    g_scanner.scanning = false;
    g_scanner.progress = 100;
    
    ESP_LOGI(TAG, "Scan completed: found %d devices", found_count);
    
    return found_count;
}

// Background task implementation
static void modbus_scanner_task(void *pvParameters)
{
    (void)pvParameters;
    // Reuse the synchronous logic but operate on s_task_config
    modbus_scanner_config_t *config = &s_task_config;

    // Mark scanning
    g_scanner.scanning = true;
    g_scanner.count = 0;
    g_scanner.progress = 0;

    ESP_LOGI(TAG, "[task] Modbus scan started (async): %d-%d", config->start_address, config->end_address);

    // Apply UART settings
    if (configure_uart_from_config(config) != ESP_OK) {
        ESP_LOGE(TAG, "[task] Failed to configure UART for scan");
        g_scanner.scanning = false;
        vTaskDelete(NULL);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    uart_flush_input(UART_PORT);

    int found_count = 0;
    int total_addresses = config->end_address - config->start_address + 1;

    for (uint8_t addr = config->start_address; addr <= config->end_address; addr++) {
        if (!g_scanner.scanning) break;

        uint32_t response_time = 0;
        bool found = false;

        for (uint8_t attempt = 0; attempt < config->retries; attempt++) {
            if (modbus_send_and_receive(addr, config->function_code, config->timeout_ms, &response_time)) {
                found = true; break;
            }
            if (attempt < config->retries - 1) vTaskDelay(pdMS_TO_TICKS(50));
        }

            if (found && found_count < MAX_FOUND_DEVICES) {
            g_scanner.devices[found_count].address = addr;
            g_scanner.devices[found_count].function_code = config->function_code;
            g_scanner.devices[found_count].response_time = response_time;
            found_count++;
            g_scanner.count = found_count;
            ESP_LOGI(TAG, "[task] Found device %d (found_count=%d)", addr, found_count);
        }

        int progress_val = (addr - config->start_address + 1) * 100 / total_addresses;
        g_scanner.progress = (uint8_t)progress_val;
        ESP_LOGD(TAG, "[task] progress=%d%% (addr=%d)", g_scanner.progress, addr);

        vTaskDelay(pdMS_TO_TICKS(100));
    }

    // Restore UART settings from web layer
    uint32_t saved_baud = 0; int saved_data_bits = 8; char saved_parity[16] = {0}; int saved_stop_bits = 1; bool saved_rtscts = false;
    if (web_get_port_settings(&saved_baud, &saved_data_bits, saved_parity, sizeof(saved_parity), &saved_stop_bits, &saved_rtscts)) {
        uart_word_length_t wl = (saved_data_bits == 7) ? UART_DATA_7_BITS : UART_DATA_8_BITS;
        uart_set_word_length(UART_PORT, wl);
        uart_stop_bits_t sb = (saved_stop_bits == 2) ? UART_STOP_BITS_2 : UART_STOP_BITS_1;
        uart_set_stop_bits(UART_PORT, sb);
        uart_parity_t p = UART_PARITY_DISABLE;
        if (strcmp(saved_parity, "even") == 0) p = UART_PARITY_EVEN; else if (strcmp(saved_parity, "odd") == 0) p = UART_PARITY_ODD;
        uart_set_parity(UART_PORT, p);
        if (saved_baud > 0) uart_set_baudrate(UART_PORT, saved_baud);
        ESP_LOGI(TAG, "[task] UART restored from web settings: baud=%u data=%d parity=%s stop=%d", saved_baud, saved_data_bits, saved_parity, saved_stop_bits);
    }
    uart_flush_input(UART_PORT);

    // Finalize
    g_scanner.scanning = false;
    g_scanner.progress = 100;
    ESP_LOGI(TAG, "[task] Modbus scan completed: found %d devices", found_count);

    s_scanner_task = NULL;
    vTaskDelete(NULL);
}

// Start async scan
bool modbus_scanner_start(const modbus_scanner_config_t *config)
{
    if (!config) return false;
    if (s_scanner_lock == NULL) {
        s_scanner_lock = xSemaphoreCreateMutex();
        if (s_scanner_lock == NULL) return false;
    }

    if (xSemaphoreTake(s_scanner_lock, pdMS_TO_TICKS(50)) != pdTRUE) return false;
    if (g_scanner.scanning || s_scanner_task != NULL) {
        xSemaphoreGive(s_scanner_lock);
        return false;
    }

    // copy config safely
    memcpy(&s_task_config, config, sizeof(modbus_scanner_config_t));
    // copy parity string into local buffer and point to it
    strncpy(s_task_parity, config->parity ? config->parity : "none", sizeof(s_task_parity)-1);
    s_task_parity[sizeof(s_task_parity)-1] = '\0';
    s_task_config.parity = s_task_parity;

    BaseType_t r = xTaskCreate(modbus_scanner_task, "modbus_scan", 4096, NULL, 5, &s_scanner_task);
    xSemaphoreGive(s_scanner_lock);
    return r == pdPASS;
}

// Получить последние результаты сканирования
int modbus_scanner_get_last_results(modbus_device_t *devices, int max_count)
{
    if (!devices || max_count <= 0) {
        return 0;
    }
    
    int copy_count = g_scanner.count < max_count ? g_scanner.count : max_count;
    
    if (copy_count > 0) {
        memcpy(devices, g_scanner.devices, copy_count * sizeof(modbus_device_t));
    }
    
    return copy_count;
}

// Получить статус сканирования
bool modbus_scanner_is_scanning(void)
{
    return g_scanner.scanning;
}

// Получить прогресс
uint8_t modbus_scanner_get_progress(void)
{
    return g_scanner.progress;
}

// Получить конфигурацию по умолчанию
modbus_scanner_config_t modbus_scanner_get_default_config(void)
{
    modbus_scanner_config_t config = {
        .baudrate = 9600,
        .data_bits = 8,
        .parity = "none",
        .stop_bits = 1,
        .start_address = 1,
        .end_address = 247,
        .function_code = 3,  // Read Holding Registers
        .timeout_ms = 500,
        .retries = 2
    };
    return config;
}
