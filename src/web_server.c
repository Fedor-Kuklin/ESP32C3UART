#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "cJSON.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#include "web_server.h"
#include "mqtt_modbus.h"
#include "uart_comm.h"

// Глобальные переменные (объявления)
extern int tcp_client_count;
extern bool rs485_mode;
extern int tcp_clients[4];

#define RS485_DE_RE_PIN    10
#define MUX_SEL_PIN        9
#define UART_PORT_NUM      UART_NUM_0

static const char *TAG = "WebServer";

// (объявления уже сделаны выше)

// HTML страница управления
static const char html_page[] = 
"<!DOCTYPE html>"
"<html>"
"<head>"
"<meta charset=\"UTF-8\">"
"<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">"
"<title>ESP32 RS485/RS232 Converter</title>"
"<style>"
"body { font-family: Arial, sans-serif; margin: 20px; background: #f0f0f0; }"
".container { max-width: 800px; margin: 0 auto; background: white; padding: 20px; border-radius: 10px; }"
"h1 { color: #333; }"
".section { margin: 20px 0; padding: 15px; border: 1px solid #ddd; border-radius: 5px; }"
".status { background: #e8f5e9; }"
".control { background: #fff3e0; }"
".monitor { background: #f3e5f5; }"
"button { padding: 10px 20px; margin: 5px; border: none; border-radius: 5px; cursor: pointer; }"
".btn-primary { background: #2196F3; color: white; }"
".btn-success { background: #4CAF50; color: white; }"
".btn-danger { background: #f44336; color: white; }"
"input, select { padding: 8px; margin: 5px; border-radius: 3px; border: 1px solid #ccc; }"
"#log { background: #000; color: #0f0; padding: 10px; height: 200px; overflow-y: scroll; font-family: monospace; font-size: 12px; }"
"</style>"
"</head>"
"<body>"
"<div class=\"container\">"
"<h1>ESP32 RS485/RS232 Converter</h1>"

"<div class=\"section status\">"
"<h2>Статус</h2>"
"<div id=\"status\">Загрузка...</div>"
"</div>"

"<div class=\"section control\">"
"<h2>Управление</h2>"
"<div>"
"<label>Интерфейс:</label>"
"<button onclick=\"setInterface('rs485')\" class=\"btn-primary\">RS485</button>"
"<button onclick=\"setInterface('rs232')\" class=\"btn-primary\">RS232</button>"
"</div>"
"<div>"
"<label>Скорость:</label>"
"<select id=\"baudRate\">"
"<option value=\"9600\">9600</option>"
"<option value=\"19200\">19200</option>"
"<option value=\"38400\">38400</option>"
"<option value=\"57600\">57600</option>"
"<option value=\"115200\" selected>115200</option>"
"</select>"
"<button onclick=\"setBaud()\" class=\"btn-success\">Установить</button>"
"</div>"
"<div>"
"<label>Modbus RTU:</label>"
"<input type=\"number\" id=\"modbusAddr\" placeholder=\"Адрес\" value=\"1\" style=\"width: 60px;\">"
"<input type=\"number\" id=\"modbusFunc\" placeholder=\"Функция\" value=\"3\" style=\"width: 60px;\">"
"<input type=\"number\" id=\"modbusStart\" placeholder=\"Старт\" value=\"0\" style=\"width: 60px;\">"
"<input type=\"number\" id=\"modbusQty\" placeholder=\"Кол-во\" value=\"1\" style=\"width: 60px;\">"
"<button onclick=\"sendModbus()\" class=\"btn-primary\">Отправить</button>"
"</div>"
"</div>"

"<div class=\"section monitor\">"
"<h2>Мониторинг</h2>"
"<button onclick=\"clearLog()\" class=\"btn-danger\">Очистить</button>"
"<div id=\"log\"></div>"
"</div>"

"</div>"
"<script>"
"function log(msg) {"
"    var logDiv = document.getElementById('log');"
"    logDiv.innerHTML += new Date().toLocaleTimeString() + ' ' + msg + '<br>';"
"    logDiv.scrollTop = logDiv.scrollHeight;"
"}"

"function updateStatus() {"
"    fetch('/api/status').then(r => r.json()).then(data => {"
"        var status = document.getElementById('status');"
"        status.innerHTML = 'Интерфейс: ' + data.interface + '<br>' +"
"                          'TCP клиенты: ' + data.tcp_clients + '<br>' +"
"                          'MQTT: ' + (data.mqtt_connected ? 'Подключен' : 'Отключен');"
"    }).catch(err => log('Ошибка статуса: ' + err));"
"}"

"function setInterface(mode) {"
"    fetch('/api/interface', {"
"        method: 'POST',"
"        headers: {'Content-Type': 'application/json'},"
"        body: JSON.stringify({mode: mode})"
"    }).then(r => r.text()).then(r => {"
"        log('Интерфейс: ' + mode + ' - ' + r);"
"        updateStatus();"
"    });"
"}"

"function setBaud() {"
"    var baud = document.getElementById('baudRate').value;"
"    fetch('/api/baud', {"
"        method: 'POST',"
"        headers: {'Content-Type': 'application/json'},"
"        body: JSON.stringify({baud: parseInt(baud)})"
"    }).then(r => r.text()).then(r => {"
"        log('Скорость: ' + baud + ' - ' + r);"
"    });"
"}"

"function sendModbus() {"
"    var addr = parseInt(document.getElementById('modbusAddr').value);"
"    var func = parseInt(document.getElementById('modbusFunc').value);"
"    var start = parseInt(document.getElementById('modbusStart').value);"
"    var qty = parseInt(document.getElementById('modbusQty').value);"
"    "
"    fetch('/api/modbus', {"
"        method: 'POST',"
"        headers: {'Content-Type': 'application/json'},"
"        body: JSON.stringify({address: addr, function: func, start_address: start, quantity: qty})"
"    }).then(r => r.text()).then(r => {"
"        log('Modbus: ' + r);"
"    });"
"}"

"function clearLog() {"
"    document.getElementById('log').innerHTML = '';"
"}"

"setInterval(updateStatus, 2000);"
"updateStatus();"
"</script>"
"</body>"
"</html>";

// API: Статус
static esp_err_t api_status_handler(httpd_req_t *req)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "interface", rs485_mode ? "RS485" : "RS232");
    cJSON_AddNumberToObject(root, "tcp_clients", tcp_client_count);
    cJSON_AddBoolToObject(root, "mqtt_connected", mqtt_connected);
    
    char *json_str = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_str, strlen(json_str));
    
    free((void*)json_str);
    cJSON_Delete(root);
    return ESP_OK;
}

// API: Управление интерфейсом
static esp_err_t api_interface_handler(httpd_req_t *req)
{
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    
    buf[ret] = '\0';
    cJSON *json = cJSON_Parse(buf);
    
    if (json) {
        cJSON *mode = cJSON_GetObjectItem(json, "mode");
        if (mode && cJSON_IsString(mode)) {
            bool rs485 = strcmp(mode->valuestring, "rs485") == 0;
            gpio_set_level(MUX_SEL_PIN, rs485 ? 1 : 0);
            rs485_mode = rs485;
            
            httpd_resp_send(req, "OK", 2);
            ESP_LOGI(TAG, "Interface set to: %s", rs485 ? "RS485" : "RS232");
        }
        cJSON_Delete(json);
    }
    
    return ESP_OK;
}

// API: Управление скоростью
static esp_err_t api_baud_handler(httpd_req_t *req)
{
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    
    buf[ret] = '\0';
    cJSON *json = cJSON_Parse(buf);
    
    if (json) {
        cJSON *baud = cJSON_GetObjectItem(json, "baud");
        if (baud && cJSON_IsNumber(baud)) {
            uart_set_baudrate(UART_PORT_NUM, baud->valueint);
            httpd_resp_send(req, "OK", 2);
            ESP_LOGI(TAG, "Baud rate set to: %d", baud->valueint);
        }
        cJSON_Delete(json);
    }
    
    return ESP_OK;
}

// API: Modbus RTU запрос
static esp_err_t api_modbus_handler(httpd_req_t *req)
{
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    
    buf[ret] = '\0';
    cJSON *json = cJSON_Parse(buf);
    
    if (json) {
        cJSON *addr = cJSON_GetObjectItem(json, "address");
        cJSON *func = cJSON_GetObjectItem(json, "function");
        cJSON *start = cJSON_GetObjectItem(json, "start_address");
        cJSON *qty = cJSON_GetObjectItem(json, "quantity");
        
        if (addr && func && start && qty) {
            // Формирование Modbus RTU запроса
            uint8_t frame[8];
            frame[0] = addr->valueint;
            frame[1] = func->valueint;
            frame[2] = start->valueint >> 8;
            frame[3] = start->valueint & 0xFF;
            frame[4] = qty->valueint >> 8;
            frame[5] = qty->valueint & 0xFF;
            
            // CRC16
            uint16_t crc = 0xFFFF;
            for (int i = 0; i < 6; i++) {
                crc ^= frame[i];
                for (int j = 0; j < 8; j++) {
                    if (crc & 0x0001) {
                        crc = (crc >> 1) ^ 0xA001;
                    } else {
                        crc >>= 1;
                    }
                }
            }
            frame[6] = crc & 0xFF;
            frame[7] = crc >> 8;
            
            // Отправляем через UART очередь
            uint32_t tx_id = 0;
            if (!uart_send_data(frame, 8, pdMS_TO_TICKS(100), &tx_id)) {
                httpd_resp_send(req, "QueueFull", 9);
                ESP_LOGW(TAG, "Modbus RTU queue full, cannot send");
            } else {
                httpd_resp_send(req, "Sent", 4);
                ESP_LOGI(TAG, "Modbus RTU enqueued id=%u: addr=%d, func=%d", tx_id, addr->valueint, func->valueint);
            }
        }
        cJSON_Delete(json);
    }
    
    return ESP_OK;
}

// HTML страница
static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, html_page, strlen(html_page));
    return ESP_OK;
}

// Инициализация веб-сервера
void web_server_init(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.ctrl_port = 32768;
    config.max_open_sockets = 7;
    config.max_uri_handlers = 10;
    
    httpd_handle_t server = NULL;
    
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t root_uri = {
            .uri = "/",
            .method = HTTP_GET,
            .handler = root_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &root_uri);
        
        httpd_uri_t api_status_uri = {
            .uri = "/api/status",
            .method = HTTP_GET,
            .handler = api_status_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_status_uri);
        
        httpd_uri_t api_interface_uri = {
            .uri = "/api/interface",
            .method = HTTP_POST,
            .handler = api_interface_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_interface_uri);
        
        httpd_uri_t api_baud_uri = {
            .uri = "/api/baud",
            .method = HTTP_POST,
            .handler = api_baud_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_baud_uri);
        
        httpd_uri_t api_modbus_uri = {
            .uri = "/api/modbus",
            .method = HTTP_POST,
            .handler = api_modbus_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_modbus_uri);
        
        ESP_LOGI(TAG, "Web server started on port 80");
    } else {
        ESP_LOGE(TAG, "Failed to start web server");
    }
}