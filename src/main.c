#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_vfs.h"
#include "esp_vfs_usb_serial_jtag.h"
#include "driver/usb_serial_jtag.h"
#include <stdarg.h> // for custom vprintf
#include "modbus_tcp.h"
#include "mqtt_modbus.h"
#include "web_server.h"
#include "uart_comm.h"

// USB log file pointer
static FILE *usb_log_fp = NULL;

// Custom vprintf that writes logs only to USB CDC when available
static int usb_vprintf(const char *fmt, va_list ap)
{
    if (usb_log_fp) {
        // Format into stack buffer to avoid reentrancy issues
        char buf[512];
        int n = vsnprintf(buf, sizeof(buf), fmt, ap);
        if (n > 0) {
            fwrite(buf, 1, n, usb_log_fp);
            fflush(usb_log_fp);
        }
        return n;
    }
    // USB not ready: drop logs to avoid them being sent to UART0
    return 0;
}


// Конфигурация UART
#define UART_PORT_NUM      UART_NUM_0
#define UART_TX_PIN        21
#define UART_RX_PIN        20
#define UART_RTS_PIN       2
#define UART_CTS_PIN       3

// Конфигурация RS485/RS232
#define RS485_DE_RE_PIN    10
#define MUX_SEL_PIN        4

#define ENABLE_AP          9

// Конфигурация TCP
#define TCP_PORT           5000
#define TCP_MAX_CLIENTS    4
#define TCP_BUFFER_SIZE    2048
#define UART_BUFFER_SIZE   2048

static const char *TAG = "WiFi_RS485";

// Глобальные переменные
int tcp_clients[TCP_MAX_CLIENTS];
int tcp_client_count = 0;
bool rs485_mode = true; // true = RS485, false = RS232

// AP mode state and prototypes
static volatile bool ap_mode_enabled = false;
void enable_ap_mode(void);
void button_monitor_task(void *pvParameters);
// Объявите глобальную переменную для статуса WiFi (перенесено вверх чтобы функции видели переменную)
static volatile bool wifi_connected = false;
static EventGroupHandle_t wifi_event_group;

// Загрузить выбор интерфейса из NVS
void load_interface_mode_from_nvs(void)
{
    nvs_handle_t nvs_handle;
    if (nvs_open("storage", NVS_READONLY, &nvs_handle) == ESP_OK) {
        uint8_t mode = 0;
        if (nvs_get_u8(nvs_handle, "interface_mode", &mode) == ESP_OK) {
            rs485_mode = (mode != 0);
            ESP_LOGI(TAG, "Loaded interface mode from NVS: %s", rs485_mode ? "RS485" : "RS232");
        } else {
            ESP_LOGI(TAG, "No saved interface mode, using default (RS485)");
        }
        nvs_close(nvs_handle);
    }
}

// Инициализация GPIO
void gpio_init(void)
{
    // Конфигурация для DE/RE пина RS485
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << RS485_DE_RE_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
    
    // Конфигурация для MUX_SEL (если используется)
    if (MUX_SEL_PIN >= 0) {
        gpio_config_t mux_conf = {
            .pin_bit_mask = (1ULL << MUX_SEL_PIN),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&mux_conf);
        gpio_set_level(MUX_SEL_PIN, rs485_mode ? 1 : 0);
    }
    
    // Устанавливаем начальное состояние - всегда RX режим
    gpio_set_level(RS485_DE_RE_PIN, 0); // 0 = RX, 1 = TX

    // Конфигурация для кнопки переключения в AP (active-low, внутренний pull-up)
    if (ENABLE_AP >= 0) {
        gpio_config_t ap_btn_conf = {
            .pin_bit_mask = (1ULL << ENABLE_AP),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&ap_btn_conf);
        ESP_LOGI(TAG, "AP button configured on GPIO%d (active-low)", ENABLE_AP);
    }
    
    ESP_LOGI(TAG, "GPIO initialized: RS485_DE_RE=%d (0=RX, 1=TX), MUX_SEL=%d", 
             RS485_DE_RE_PIN, MUX_SEL_PIN);
}

// Инициализация UART
void uart_init(void)
{
    ESP_LOGI(TAG, "Initializing UART...");
    
    // Удаляем старый драйвер если был
    uart_driver_delete(UART_PORT_NUM);
    vTaskDelay(100 / portTICK_PERIOD_MS);
    
    // Конфигурация UART — используем значения по умолчанию, но затем пробуем загрузить из NVS
    uart_config_t uart_config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 122,
        .source_clk = UART_SCLK_DEFAULT
    };

    // Попробуем прочитать сохранённые параметры порта из NVS
    nvs_handle_t nvs_handle;
    if (nvs_open("storage", NVS_READONLY, &nvs_handle) == ESP_OK) {
        uint32_t baud = 0;
        int32_t data_bits = 0;
        char parity_buf[8] = {0};
        int32_t stop_bits = 0;
        uint8_t rtscts = 0;
        size_t parity_len = sizeof(parity_buf);

        if (nvs_get_u32(nvs_handle, "port_baud", &baud) == ESP_OK && baud != 0) {
            uart_config.baud_rate = baud;
            ESP_LOGI(TAG, "Loaded baud from NVS: %u", baud);
        }
        if (nvs_get_i32(nvs_handle, "port_data_bits", &data_bits) == ESP_OK) {
            uart_config.data_bits = (data_bits == 7) ? UART_DATA_7_BITS : UART_DATA_8_BITS;
            ESP_LOGI(TAG, "Loaded data bits from NVS: %d", data_bits);
        }
        if (nvs_get_str(nvs_handle, "port_parity", parity_buf, &parity_len) == ESP_OK) {
            if (strcmp(parity_buf, "even") == 0) uart_config.parity = UART_PARITY_EVEN;
            else if (strcmp(parity_buf, "odd") == 0) uart_config.parity = UART_PARITY_ODD;
            else uart_config.parity = UART_PARITY_DISABLE;
            ESP_LOGI(TAG, "Loaded parity from NVS: %s", parity_buf);
        }
        if (nvs_get_i32(nvs_handle, "port_stop_bits", &stop_bits) == ESP_OK) {
            uart_config.stop_bits = (stop_bits == 2) ? UART_STOP_BITS_2 : UART_STOP_BITS_1;
            ESP_LOGI(TAG, "Loaded stop bits from NVS: %d", stop_bits);
        }
        if (nvs_get_u8(nvs_handle, "port_rtscts", &rtscts) == ESP_OK) {
            if (rtscts) {
                uart_config.flow_ctrl = UART_HW_FLOWCTRL_CTS_RTS;
                uart_config.rx_flow_ctrl_thresh = 122;
            } else {
                uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
                uart_config.rx_flow_ctrl_thresh = 0;
            }
            ESP_LOGI(TAG, "Loaded RTS/CTS from NVS: %d", rtscts);
        }

        nvs_close(nvs_handle);
    } else {
        ESP_LOGI(TAG, "No saved port settings in NVS, using defaults");
    }
    
    // Устанавливаем параметры
    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &uart_config));
    
    // Устанавливаем пины (для ESP32-C3)
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT_NUM, 
                                 UART_TX_PIN, 
                                 UART_RX_PIN, 
                                 UART_RTS_PIN, 
                                 UART_CTS_PIN));
    
    // Устанавливаем драйвер с увеличенным буфером
    esp_err_t err = uart_driver_install(UART_PORT_NUM, 
                                        UART_BUFFER_SIZE * 2,  // RX буфер
                                        UART_BUFFER_SIZE,      // TX буфер
                                        0,                     // очередь событий
                                        NULL,                  // указатель на очередь
                                        0);                    // флаги
    
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART driver install failed: %s", esp_err_to_name(err));
        return;
    }
    
    // Очищаем буфер UART
    uint8_t dummy[128];
    while (uart_read_bytes(UART_PORT_NUM, dummy, sizeof(dummy), 10 / portTICK_PERIOD_MS) > 0) {
        // Просто очищаем
    }
    
    ESP_LOGI(TAG, "UART initialized: port=%d, tx=%d, rx=%d, baud=%d",
             UART_PORT_NUM, UART_TX_PIN, UART_RX_PIN, uart_config.baud_rate);
    
}

// Отправка логов через USB CDC
void usb_cdc_log(const char *log) {
    FILE *usb_cdc = fopen("/dev/usb_serial_jtag", "w");
    if (usb_cdc != NULL) {
        fwrite(log, 1, strlen(log), usb_cdc);
        fclose(usb_cdc);
    }
}

// Задача чтения UART
void uart_read_task(void *pvParameters)
{
    // Регистрируем эту задачу в watchdog
    esp_task_wdt_add(xTaskGetCurrentTaskHandle());
    
    uint8_t *data = malloc(UART_BUFFER_SIZE);
    if (data == NULL) {
        ESP_LOGE(TAG, "uart_read_task: failed to allocate RX buffer");
        vTaskDelete(NULL);
        return;
    }
    static int total_bytes_received = 0;
    
    ESP_LOGI(TAG, "UART read task started");
    
    // Очищаем буфер UART при старте
    uint8_t dummy[256];
    while (uart_read_bytes(UART_PORT_NUM, dummy, sizeof(dummy), 10 / portTICK_PERIOD_MS) > 0) {
        esp_task_wdt_reset(); // Сбрасываем watchdog
        vTaskDelay(1 / portTICK_PERIOD_MS);
    }
    
    while (1) {
        esp_task_wdt_reset(); // Сбрасываем watchdog в начале цикла
        
        // В RS485 режиме всегда в RX (DE=0) при чтении, но не мешаем активной передаче
        if (rs485_mode) {
            if (!uart_comm_is_tx_active()) {
                gpio_set_level(RS485_DE_RE_PIN, 0);
            } else {
                ESP_LOGD(TAG, "uart_read_task: TX active, skip setting DE=0");
            }
        }
        
        // Проверяем сколько данных доступно
        size_t available = 0;
        uart_get_buffered_data_len(UART_PORT_NUM, &available);
        
        if (available > 0) {
            // Читаем данные с небольшим таймаутом
            int to_read = (available < UART_BUFFER_SIZE) ? available : UART_BUFFER_SIZE;
            int len = uart_read_bytes(UART_PORT_NUM, data, to_read, pdMS_TO_TICKS(100));

            if (len > 0) {
                total_bytes_received += len;
                
                // Добавляем запись в веб-лог (UI монитор)
                web_uart_log_add("RX", data, len);

                ESP_LOGI(TAG, "UART RX: %d bytes", len);
                ESP_LOG_BUFFER_HEXDUMP(TAG, data, len, ESP_LOG_INFO);

                // Краткое представление первых байт
                char hex_str[64] = {0};
                int show_len = len > 16 ? 16 : len;
                for (int i = 0; i < show_len; i++) {
                    snprintf(hex_str + i * 3, 4, "%02X ", data[i]);
                }
                ESP_LOGI(TAG, "Data (first %d bytes): %s%s", show_len, hex_str, len > show_len ? "..." : "");

                // Отправка TCP клиентам
                for (int i = 0; i < TCP_MAX_CLIENTS; i++) {
                    if (tcp_clients[i] >= 0) {
                        ESP_LOGI(TAG, "Forwarding to TCP client %d: %d bytes", tcp_clients[i], len);
                        ESP_LOG_BUFFER_HEXDUMP(TAG, data, len, ESP_LOG_INFO);

                        int sent = send(tcp_clients[i], data, len, 0);
                        if (sent != len) {
                            ESP_LOGE(TAG, "TCP send failed: %d/%d bytes", sent, len);
                        }
                    }
                }
                
                // Публикация в MQTT
                if (mqtt_connected) {
                    char hex_str_mqtt[128] = {0};
                    int mqtt_len = len > 16 ? 16 : len;
                    for (int i = 0; i < mqtt_len; i++) {
                        snprintf(hex_str_mqtt + i * 2, 3, "%02X", data[i]);
                    }
                    mqtt_publish_data("uart/rx", hex_str_mqtt);
                }

                // Вставляем информацию о последней передаче для сопоставления
                uint32_t last_id = uart_comm_get_last_tx_id();
                if (last_id != 0) {
                    ESP_LOGI(TAG, "UART RX: associated last TX id=%u", last_id);
                }
            }
        } else {
            // Нет данных - небольшая задержка
            vTaskDelay(10 / portTICK_PERIOD_MS);
        }
        
        // Сбрасываем watchdog перед следующей итерацией
        esp_task_wdt_reset();
        vTaskDelay(1 / portTICK_PERIOD_MS); // Минимальная задержка
    }
}

// Задача TCP сервера
void tcp_server_task(void *pvParameters)
{
    // Регистрируем эту задачу в watchdog
    esp_task_wdt_add(xTaskGetCurrentTaskHandle());
    
    struct sockaddr_in server_addr, client_addr;
    socklen_t client_addr_len = sizeof(client_addr);
    int server_sock, client_sock;
    
    // Инициализация массива клиентов
    for (int i = 0; i < TCP_MAX_CLIENTS; i++) {
        tcp_clients[i] = -1;
    }
    
    // Создание сокета
    server_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (server_sock < 0) {
        ESP_LOGE(TAG, "Unable to create socket");
        vTaskDelete(NULL);
    }
    
    // Настройка сокета
    int opt = 1;
    setsockopt(server_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port = htons(TCP_PORT);
    
    // Привязка сокета
    if (bind(server_sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        ESP_LOGE(TAG, "Socket unable to bind");
        close(server_sock);
        vTaskDelete(NULL);
    }
    
    // Прослушивание
    if (listen(server_sock, TCP_MAX_CLIENTS) < 0) {
        ESP_LOGE(TAG, "Socket unable to listen");
        close(server_sock);
        vTaskDelete(NULL);
    }
    
    ESP_LOGI(TAG, "TCP server started on port %d", TCP_PORT);
    
    // Устанавливаем неблокирующий режим
    fcntl(server_sock, F_SETFL, O_NONBLOCK);
    
    while (1) {
        esp_task_wdt_reset(); // Сбрасываем watchdog
        
        client_sock = accept(server_sock, (struct sockaddr *)&client_addr, &client_addr_len);
        
        if (client_sock < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                // Нет новых подключений - это нормально
                vTaskDelay(100 / portTICK_PERIOD_MS);
                continue;
            }
            ESP_LOGE(TAG, "Unable to accept connection: %s", strerror(errno));
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            continue;
        }
        
        // Добавление клиента
        if (tcp_client_count < TCP_MAX_CLIENTS) {
            for (int i = 0; i < TCP_MAX_CLIENTS; i++) {
                if (tcp_clients[i] == -1) {
                    tcp_clients[i] = client_sock;
                    tcp_client_count++;
                    ESP_LOGI(TAG, "TCP client connected: %s:%d", 
                             inet_ntoa(client_addr.sin_addr), ntohs(client_addr.sin_port));
                    break;
                }
            }
        } else {
            ESP_LOGW(TAG, "Max clients reached, rejecting connection");
            close(client_sock);
        }
        
        esp_task_wdt_reset(); // Еще раз сбрасываем перед следующей итерацией
        taskYIELD(); // Даем chance другим задачам выполняться
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}

// Задача TCP клиента (чтение от TCP и отправка в UART)
void tcp_read_task(void *pvParameters)
{
    // Регистрируем эту задачу в watchdog
    esp_task_wdt_add(xTaskGetCurrentTaskHandle());
    
    uint8_t *data = malloc(TCP_BUFFER_SIZE);
    if (data == NULL) {
        ESP_LOGE(TAG, "tcp_read_task: failed to allocate buffer");
        vTaskDelete(NULL);
        return;
    }
    fd_set readfds;
    struct timeval tv;
    
    ESP_LOGI(TAG, "TCP read task started");
    
    while (1) {
        esp_task_wdt_reset(); // Сбрасываем watchdog
        
        // Используем select для мониторинга сокетов
        FD_ZERO(&readfds);
        int max_fd = -1;
        
        for (int i = 0; i < TCP_MAX_CLIENTS; i++) {
            if (tcp_clients[i] >= 0) {
                FD_SET(tcp_clients[i], &readfds);
                if (tcp_clients[i] > max_fd) max_fd = tcp_clients[i];
            }
        }
        
        if (max_fd == -1) {
            // Нет клиентов - длинная задержка
            esp_task_wdt_reset();
            vTaskDelay(500 / portTICK_PERIOD_MS);
            continue;
        }
        
        tv.tv_sec = 0;
        tv.tv_usec = 500000; // 500ms timeout (было 100ms)
        
        int activity = select(max_fd + 1, &readfds, NULL, NULL, &tv);
        
        if (activity > 0) {
            for (int i = 0; i < TCP_MAX_CLIENTS; i++) {
                if (tcp_clients[i] >= 0 && FD_ISSET(tcp_clients[i], &readfds)) {
                    int len = recv(tcp_clients[i], data, TCP_BUFFER_SIZE, 0);
                    
                    if (len > 0) {
                        
                        ESP_LOGI(TAG, "TCP -> UART: %d bytes", len);
                        ESP_LOG_BUFFER_HEXDUMP(TAG, data, len, ESP_LOG_INFO);

                        // Inline hex for easy reading
                        char tcp_hex[192] = {0};
                        int tcp_show = len > 64 ? 64 : len;
                        for (int t = 0; t < tcp_show; t++) {
                            snprintf(tcp_hex + t * 3, 4, "%02X ", data[t]);
                        }
                        ESP_LOGI(TAG, "TCP RX (first %d): %s%s", tcp_show, tcp_hex, len > tcp_show ? "..." : "");

                        // Безопасная отправка через очередь UART (DE-управление внутри)
                        uint32_t tx_id = 0;
                        if (!uart_send_data(data, len, pdMS_TO_TICKS(50), &tx_id)) {
                            ESP_LOGW(TAG, "UART TX queue full, dropping %d bytes", len);
                        } else {
                            ESP_LOGI(TAG, "Enqueued %d bytes for UART TX (id=%u)", len, tx_id);
                        }
                        
                    } else if (len == 0) {
                        // Клиент отключился
                        ESP_LOGI(TAG, "TCP client %d disconnected", i);
                        close(tcp_clients[i]);
                        tcp_clients[i] = -1;
                        tcp_client_count--;
                    }
                    
                    // Сбрасываем watchdog  и даем chance другим задачам
                    esp_task_wdt_reset();
                    taskYIELD();
                }
            }
        } else {
            // Нет активности - короткая задержка
            vTaskDelay(50 / portTICK_PERIOD_MS);
        }
        
        esp_task_wdt_reset(); // Еще раз сбрасываем перед следующей итерацией
        taskYIELD(); // Даем chance другим задачам
    }
}

// Инициализация USB CDC через USB Serial JTAG
void usb_cdc_init(void) {
    ESP_LOGI(TAG, "Initializing USB Serial JTAG...");
    
    // Конфигурация драйвера USB Serial JTAG
    usb_serial_jtag_driver_config_t driver_config = {
        .tx_buffer_size = 512,
        .rx_buffer_size = 512,
    };
    
    // Устанавливаем драйвер
    esp_err_t ret = usb_serial_jtag_driver_install(&driver_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to install USB Serial JTAG driver: %s", esp_err_to_name(ret));
        return;
    }
    
    // Используем VFS для USB Serial JTAG
    ret = esp_vfs_dev_usb_serial_jtag_register();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to setup VFS for USB Serial JTAG: %s", esp_err_to_name(ret));
        return;
    }
    
    // Устанавливаем окончания строк
    esp_vfs_dev_usb_serial_jtag_set_rx_line_endings(ESP_LINE_ENDINGS_CR);
    esp_vfs_dev_usb_serial_jtag_set_tx_line_endings(ESP_LINE_ENDINGS_CRLF);

    // Открываем дескриптор /dev/usb_serial_jtag для логов и перенаправляем stdout/stderr
    usb_log_fp = fopen("/dev/usb_serial_jtag", "w");
    if (usb_log_fp != NULL) {
        setvbuf(usb_log_fp, NULL, _IOLBF, 0); // line buffered for direct writes
        // Redirect C stdout/stderr to USB CDC so printf/puts go to USB instead of UART0
        if (freopen("/dev/usb_serial_jtag", "w", stdout) != NULL) {
            setvbuf(stdout, NULL, _IOLBF, 0);
        }
        if (freopen("/dev/usb_serial_jtag", "w", stderr) != NULL) {
            setvbuf(stderr, NULL, _IOLBF, 0);
        }
        // vprintf уже установлен на usb_vprintf в app_main; гарантируем, что он остается установлен
        esp_log_set_vprintf(usb_vprintf);
        ESP_LOGI(TAG, "USB logging enabled (esp_log and stdout/stderr -> /dev/usb_serial_jtag)");
    } else {
        ESP_LOGW(TAG, "Failed to open /dev/usb_serial_jtag for logging; usb_vprintf remains active to drop logs until USB is ready");
        // Ничего дополнительно делать не нужно — usb_vprintf уже установлен в app_main
    }
    
    ESP_LOGI(TAG, "USB Serial JTAG initialized successfully");
}


// Switch WiFi to AP mode with static IP and given SSID/password
void enable_ap_mode(void)
{
    if (ap_mode_enabled) return;

    ESP_LOGI(TAG, "enable_ap_mode: Switching to AP mode (button long-press)");

    // Stop WiFi if running
    esp_wifi_stop();

    // Create default AP netif (if not already created)
    esp_netif_create_default_wifi_ap();
    esp_netif_t *ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (ap_netif != NULL) {
        // Configure static IP 192.168.1.1/24
        esp_netif_dhcps_stop(ap_netif);
        esp_netif_ip_info_t ip_info;
        IP4_ADDR(&ip_info.ip, 192, 168, 1, 1);
        IP4_ADDR(&ip_info.gw, 192, 168, 1, 1);
        IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);
        esp_err_t r = esp_netif_set_ip_info(ap_netif, &ip_info);
        if (r != ESP_OK) {
            ESP_LOGW(TAG, "Failed to set AP IP info: %s", esp_err_to_name(r));
        }
        esp_netif_dhcps_start(ap_netif);
    } else {
        ESP_LOGW(TAG, "AP netif handle not found; static IP may not be applied");
    }

    // AP config
    wifi_config_t ap_config = {0};
    const char *ap_ssid = "ESP32C3";
    const char *ap_pass = "111111"; // user-specified password
    strncpy((char*)ap_config.ap.ssid, ap_ssid, sizeof(ap_config.ap.ssid)-1);
    ap_config.ap.ssid_len = 0;
    strncpy((char*)ap_config.ap.password, ap_pass, sizeof(ap_config.ap.password)-1);
    ap_config.ap.channel = 1;
    ap_config.ap.max_connection = 4;
    ap_config.ap.beacon_interval = 100;

    // If password too short for WPA, fall back to open auth and log warning
    if (strlen(ap_pass) < 8) {
        ap_config.ap.authmode = WIFI_AUTH_OPEN;
        ESP_LOGW(TAG, "AP password too short for WPA, starting open network (password ignored)");
    } else {
        ap_config.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;
    }

    // use APSTA so STA interface is still present (needed for later configuration)
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
    esp_err_t start_ret = esp_wifi_start();
    if (start_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start WiFi AP: %s", esp_err_to_name(start_ret));
        return;
    }

    ap_mode_enabled = true;
    wifi_connected = false;
    ESP_LOGI(TAG, "AP started: SSID='%s', IP=192.168.1.1/24", ap_ssid);
}


// Button monitor task: long-press (>5s) on ENABLE_AP (active-low) switches to AP
void button_monitor_task(void *pvParameters)
{
    const TickType_t poll_delay = pdMS_TO_TICKS(200);
    const int64_t required_ms = 5000;
    int64_t pressed_ms = 0;

    ESP_LOGI(TAG, "Button monitor task started on GPIO%d", ENABLE_AP);

    while (1) {
        int level = gpio_get_level(ENABLE_AP);
        if (level == 0) { // pressed (active-low)
            pressed_ms += 200;
            if (pressed_ms >= required_ms) {
                // trigger once
                if (!ap_mode_enabled) {
                    enable_ap_mode();
                }
                // wait for release to allow re-trigger
                while (gpio_get_level(ENABLE_AP) == 0) {
                    vTaskDelay(poll_delay);
                }
                pressed_ms = 0;
            }
        } else {
            pressed_ms = 0;
        }
        vTaskDelay(poll_delay);
    }
}


void wait_for_wifi_connection(void);
void uart_test_task(void *pvParameters);

// Обработчик событий WiFi (неблокирующий)
static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                              int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT) {
        if (event_id == WIFI_EVENT_STA_START) {
            ESP_LOGI(TAG, "WiFi STA started");
            esp_wifi_connect();
        } 
        else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
            wifi_connected = false;
            ESP_LOGW(TAG, "WiFi disconnected, reconnecting...");
            vTaskDelay(5000 / portTICK_PERIOD_MS);
            esp_wifi_connect();
        }
    } 
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        wifi_connected = true;
        xEventGroupSetBits(wifi_event_group, BIT0); // Устанавливаем флаг подключения
    }
}

// Неблокирующая инициализация WiFi
void wifi_init(void)
{
    ESP_LOGI(TAG, "Initializing WiFi (non-blocking)...");
    
    // Создаем группу событий
    wifi_event_group = xEventGroupCreate();
    
    // Инициализация NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    
    // Инициализация сетевого стека
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    
    // Создание WiFi STA
    esp_netif_t *sta = esp_netif_create_default_wifi_sta();
    (void)sta;
    
    // Инициализация WiFi
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    
    // Регистрация обработчиков событий
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                       ESP_EVENT_ANY_ID,
                                                       &wifi_event_handler,
                                                       NULL,
                                                       NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                       IP_EVENT_STA_GOT_IP,
                                                       &wifi_event_handler,
                                                       NULL,
                                                       NULL));
    
    // Конфигурация WiFi: пытаемся загрузить из NVS, иначе используем значения по умолчанию
    wifi_config_t wifi_config = { 0 };

    // Значения по умолчанию
    const char *def_ssid = "Keenetic-7422";
    const char *def_pass = "uPbkZw3T";

    // Буферы для чтения из NVS
    char ssid_buf[33] = {0};
    char pass_buf[65] = {0};
    size_t ssid_len = sizeof(ssid_buf);
    size_t pass_len = sizeof(pass_buf);

    nvs_handle_t nvs_handle;
    if (nvs_open("storage", NVS_READONLY, &nvs_handle) == ESP_OK) {
        if (nvs_get_str(nvs_handle, "wifi_ssid", ssid_buf, &ssid_len) == ESP_OK) {
            strncpy((char*)wifi_config.sta.ssid, ssid_buf, sizeof(wifi_config.sta.ssid)-1);
            ESP_LOGI(TAG, "Loaded SSID from NVS: %s", ssid_buf);
        } else {
            strncpy((char*)wifi_config.sta.ssid, def_ssid, sizeof(wifi_config.sta.ssid)-1);
            ESP_LOGI(TAG, "Using default SSID: %s", def_ssid);
        }

        if (nvs_get_str(nvs_handle, "wifi_pass", pass_buf, &pass_len) == ESP_OK) {
            strncpy((char*)wifi_config.sta.password, pass_buf, sizeof(wifi_config.sta.password)-1);
            ESP_LOGI(TAG, "Loaded WiFi password from NVS (hidden)");
        } else {
            strncpy((char*)wifi_config.sta.password, def_pass, sizeof(wifi_config.sta.password)-1);
            ESP_LOGI(TAG, "Using default WiFi password");
        }

        nvs_close(nvs_handle);
    } else {
        // Не удалось открыть NVS — используем значения по умолчанию
        strncpy((char*)wifi_config.sta.ssid, def_ssid, sizeof(wifi_config.sta.ssid)-1);
        strncpy((char*)wifi_config.sta.password, def_pass, sizeof(wifi_config.sta.password)-1);
        ESP_LOGW(TAG, "NVS open failed, using default WiFi credentials");
    }

    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.sta.pmf_cfg.capable = true;
    wifi_config.sta.pmf_cfg.required = false;
    
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    
    ESP_LOGI(TAG, "WiFi initialization finished (non-blocking mode)");
}

// Задача для проверки статуса WiFi
void wifi_status_task(void *arg)
{
    // Ждем подключения к WiFi
    ESP_LOGI(TAG, "Waiting for WiFi connection...");
    xEventGroupWaitBits(wifi_event_group, BIT0, false, true, portMAX_DELAY);
    
    ESP_LOGI(TAG, "WiFi connected! Starting periodic status check...");
    
    while (1) {
        wifi_ap_record_t ap_info;
        if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
            int8_t rssi = ap_info.rssi;
            ESP_LOGI(TAG, "WiFi RSSI: %d dBm, SSID: %s", rssi, ap_info.ssid);
            
            if (rssi > -50) {
                ESP_LOGI(TAG, "Signal: Excellent");
            } else if (rssi > -60) {
                ESP_LOGI(TAG, "Signal: Good");
            } else if (rssi > -70) {
                ESP_LOGI(TAG, "Signal: Fair");
            } else {
                ESP_LOGW(TAG, "Signal: Weak");
            }
        }
        
        vTaskDelay(10000 / portTICK_PERIOD_MS);
    }
}

// Функция диагностики UART
void uart_diagnostics(void)
{
    ESP_LOGI(TAG, "=== UART Diagnostics ===");
    
    // Проверяем конфигурацию
    uint32_t baud_rate;
    uart_get_baudrate(UART_PORT_NUM, &baud_rate);
    ESP_LOGI(TAG, "Current baud rate: %lu", baud_rate);
    
    // Проверяем буферы
    size_t rx_buffered;
    uart_get_buffered_data_len(UART_PORT_NUM, &rx_buffered);
    ESP_LOGI(TAG, "Bytes in RX buffer: %d", rx_buffered);
    
    // Проверяем пины
    ESP_LOGI(TAG, "UART Pins: TX=%d, RX=%d", UART_TX_PIN, UART_RX_PIN);
    
    // Проверяем режим
    ESP_LOGI(TAG, "RS485 mode: %s", rs485_mode ? "Enabled" : "Disabled");
    if (rs485_mode) {
        ESP_LOGI(TAG, "RS485 DE/RE Pin: GPIO%d", RS485_DE_RE_PIN);
        ESP_LOGI(TAG, "Current DE/RE state: %d", gpio_get_level(RS485_DE_RE_PIN));
    }
    
    // Тестовая отправка: убираем ASCII по UART0, чтобы не засорять линию
    ESP_LOGI(TAG, "Skipping ASCII UART diagnostic write to avoid polluting UART0");
    // Если нужна бинарная диагностика, можно использовать uart_send_data() для безопасной отправки через очередь
    // Например:
    // const uint8_t diag_frame[] = {0xAA, 0x55};
    // uint32_t diag_id = 0;
    // uart_send_data(diag_frame, sizeof(diag_frame), pdMS_TO_TICKS(50), &diag_id);
    // ESP_LOGI(TAG, "Enqueued binary diagnostic frame id=%u", diag_id);
}

void system_diagnostics_task(void *pvParameters)
{
    while (1) {
        vTaskDelay(30000 / portTICK_PERIOD_MS); // Каждые 30 секунд
        
        ESP_LOGI(TAG, "=== System Status ===");
        ESP_LOGI(TAG, "WiFi: %s", wifi_connected ? "Connected" : "Disconnected");
        ESP_LOGI(TAG, "TCP Clients: %d/%d", tcp_client_count, TCP_MAX_CLIENTS);
        ESP_LOGI(TAG, "MQTT: %s", mqtt_connected ? "Connected" : "Disconnected");
        ESP_LOGI(TAG, "RS485 Mode: %s", rs485_mode ? "Yes" : "No");
        
        // Проверка UART
        size_t buffered;
        uart_get_buffered_data_len(UART_PORT_NUM, &buffered);
        if (buffered > 0) {
            ESP_LOGW(TAG, "UART buffer has %d unprocessed bytes", buffered);
        }
        
        ESP_LOGI(TAG, "Free heap: %d bytes", esp_get_free_heap_size());
    }
}


void app_main(void)
{
    // Предотвращаем ранние выводы в UART0: перенаправляем stdout/stderr в /dev/null
    // freopen("/dev/null", "w", stdout);
    // setvbuf(stdout, NULL, _IONBF, 0);
    // freopen("/dev/null", "w", stderr);
    // setvbuf(stderr, NULL, _IONBF, 0);

    // Устанавливаем ранний vprintf, чтобы сообщения логгера не попали в UART0
    // usb_vprintf будет отбрасывать логи до тех пор, пока USB CDC не будет готов
    // if (orig_log_vprintf == NULL) {
    //     orig_log_vprintf = esp_log_set_vprintf(usb_vprintf);
    // }

    // Отключаем логи watchdog'а, чтобы они не печатались в UART0 (если они генерируются через esp_log)
    // esp_log_level_set("task_wdt", ESP_LOG_NONE);
    // esp_log_level_set("esp_task_wdt", ESP_LOG_NONE);

    // Инициализация Watchdog
    // esp_task_wdt_init(NULL); // Таймаут 5 секунд, паника при срабатывании
    // Регистрируем главный таск в WDT, чтобы esp_task_wdt_reset() не печатал "task not found"
    // esp_task_wdt_add(xTaskGetCurrentTaskHandle());
    
    // Инициализация NVS ранняя, чтобы можно было читать сохранённые настройки порта
    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES || nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    usb_cdc_init();
    ESP_LOGI(TAG, "=== ESP32-C3 WiFi to RS485/RS232 Converter ===");
    
    // Загружаем выбор интерфейса из NVS
    load_interface_mode_from_nvs();
    
    // Инициализация
    gpio_init();
    // Запускаем таск мониторинга кнопки переключения в AP (длинное нажатие >5s)
    xTaskCreate(button_monitor_task, "btn_mon", 2048, NULL, 6, NULL);
    uart_init();
    uart_comm_init();

    // Запуск UART-only теста (независимо от WiFi/TCP)
    ESP_LOGI(TAG, "Starting UART-only test: silencing most logs but enabling UART_COMM diagnostics");
    // esp_log_level_set("*", ESP_LOG_NONE); // временно отключаем вывод большинства логов на консоль
    // esp_log_level_set("UART_COMM", ESP_LOG_INFO); // включаем логи для uart_comm чтобы отследить DE/TX
    // xTaskCreate(uart_test_task, "uart_test", 2048, NULL, 5, NULL);

    // WiFi и остальная инициализация
    wifi_init();
    
    // // Ждем подключения WiFi
    int timeout = 30;
    while (!wifi_connected && timeout-- > 0) {
        esp_task_wdt_reset(); // Сбрасываем watchdog
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
    
    if (!wifi_connected) {
        ESP_LOGW(TAG, "WiFi connection timed out after 30s");
    } else {
        ESP_LOGI(TAG, "WiFi connected, proceeding with initialization");
        modbus_tcp_init();
        web_server_init();
        
        // Запускаем задачи
        xTaskCreate(uart_read_task, "uart_read", 8192, NULL, 5, NULL);
        xTaskCreate(tcp_server_task, "tcp_server", 4096, NULL, 4, NULL);
        xTaskCreate(tcp_read_task, "tcp_read", 8192, NULL, 5, NULL);
        
        ESP_LOGI(TAG, "System ready. RS485 mode: %s", rs485_mode ? "ON" : "OFF");
    }
    
    // Главный цикл с сбросом watchdog
    while (1) {
        esp_task_wdt_reset(); // Регулярно сбрасываем watchdog
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}

// Тестовая задача: циклически отправляет Modbus RTU запрос 01 03 00 00 00 0A C5 CD
void uart_test_task(void *pvParameters)
{
    const uint8_t frame[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x0A, 0xC5, 0xCD};
    ESP_LOGI(TAG, "uart_test_task started: sending test frame every 2s");

    while (1) {
        uint32_t tx_id = 0;
        if (uart_send_data(frame, sizeof(frame), pdMS_TO_TICKS(200), &tx_id)) {
            ESP_LOGI(TAG, "uart_test: enqueued test frame id=%u", tx_id);
        } else {
            ESP_LOGW(TAG, "uart_test: failed to enqueue test frame");
        }
        vTaskDelay(pdMS_TO_TICKS(2000)); // 2 секунды
    }
}