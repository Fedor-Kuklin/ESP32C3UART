#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "mqtt_client.h"
#include "cJSON.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"

#include "mqtt_modbus.h"
#include "uart_comm.h"

static const char *TAG = "MQTT_Modbus";

// Глобальные переменные
static esp_mqtt_client_handle_t mqtt_client = NULL;
bool mqtt_connected = false;
static char mqtt_topic_base[64] = "esp32/rs485";

// CRC16 для Modbus RTU
uint16_t modbus_crc16(uint8_t *data, int length)
{
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < length; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// Отправка Modbus RTU запроса через UART
int send_modbus_rtu_request(void *req_ptr)
{
    modbus_rtu_request_t *req = (modbus_rtu_request_t *)req_ptr;
    uint8_t frame[256];
    int frame_len = 0;
    
    // Формирование кадра
    frame[frame_len++] = req->address;
    frame[frame_len++] = req->function;
    frame[frame_len++] = req->start_address >> 8;
    frame[frame_len++] = req->start_address & 0xFF;
    frame[frame_len++] = req->quantity >> 8;
    frame[frame_len++] = req->quantity & 0xFF;
    
    // Добавление данных если есть
    if (req->data_len > 0) {
        memcpy(&frame[frame_len], req->data, req->data_len);
        frame_len += req->data_len;
    }
    
    // Добавление CRC
    uint16_t crc = modbus_crc16(frame, frame_len);
    frame[frame_len++] = crc & 0xFF;
    frame[frame_len++] = crc >> 8;
    
    // Отправляем через UART очередь (DE-управление выполняется в uart_tx_task)
    uint32_t tx_id = 0;
    if (!uart_send_data(frame, frame_len, pdMS_TO_TICKS(100), &tx_id)) {
        ESP_LOGE(TAG, "Failed to enqueue Modbus RTU request");
        return 0;
    }

    ESP_LOGI(TAG, "Enqueued Modbus RTU request id=%u: addr=0x%02X, func=0x%02X, len=%d", tx_id, req->address, req->function, frame_len);
    return frame_len;
}

// Обработка MQTT сообщений
// Функция может потребоваться в будущем для обработки MQTT событий
__attribute__((unused))
static void mqtt_event_handler(void *handler_args, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;
    
    switch (event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "MQTT connected");
            mqtt_connected = true;
            
            // Подписка на топики
            char topic[128];
            snprintf(topic, sizeof(topic), "%s/commands/+", mqtt_topic_base);
            esp_mqtt_client_subscribe(mqtt_client, topic, 0);
            
            snprintf(topic, sizeof(topic), "%s/modbus/+", mqtt_topic_base);
            esp_mqtt_client_subscribe(mqtt_client, topic, 0);
            break;
            
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGI(TAG, "MQTT disconnected");
            mqtt_connected = false;
            break;
            
        case MQTT_EVENT_DATA:
            ESP_LOGI(TAG, "MQTT received: topic=%.*s, data=%.*s", 
                     event->topic_len, event->topic, event->data_len, event->data);
            
            // Обработка команд
            if (strstr(event->topic, "/commands/") != NULL) {
                // Парсинг JSON команды
                cJSON *json = cJSON_ParseWithLength(event->data, event->data_len);
                if (json != NULL) {
                    cJSON *cmd = cJSON_GetObjectItem(json, "command");
                    if (cmd != NULL && cJSON_IsString(cmd)) {
                        if (strcmp(cmd->valuestring, "set_interface") == 0) {
                            cJSON *mode = cJSON_GetObjectItem(json, "mode");
                            if (mode != NULL && cJSON_IsString(mode)) {
                                bool rs485 = strcmp(mode->valuestring, "rs485") == 0;
                                gpio_set_level(MUX_SEL_PIN, rs485 ? 1 : 0);
                                ESP_LOGI(TAG, "Interface set to: %s", rs485 ? "RS485" : "RS232");
                            }
                        } else if (strcmp(cmd->valuestring, "set_baud") == 0) {
                            cJSON *baud = cJSON_GetObjectItem(json, "baud");
                            if (baud != NULL && cJSON_IsNumber(baud)) {
                                uart_set_baudrate(UART_PORT_NUM, baud->valueint);
                                ESP_LOGI(TAG, "Baud rate set to: %d", baud->valueint);
                            }
                        }
                    }
                    cJSON_Delete(json);
                }
            }
            // Обработка Modbus RTU запросов
            else if (strstr(event->topic, "/modbus/") != NULL) {
                cJSON *json = cJSON_ParseWithLength(event->data, event->data_len);
                if (json != NULL) {
                    modbus_rtu_request_t req = {0};
                    
                    cJSON *addr = cJSON_GetObjectItem(json, "address");
                    cJSON *func = cJSON_GetObjectItem(json, "function");
                    cJSON *start = cJSON_GetObjectItem(json, "start_address");
                    cJSON *qty = cJSON_GetObjectItem(json, "quantity");
                    
                    if (addr != NULL && func != NULL && start != NULL && qty != NULL) {
                        req.address = addr->valueint;
                        req.function = func->valueint;
                        req.start_address = start->valueint;
                        req.quantity = qty->valueint;
                        
                        send_modbus_rtu_request(&req);
                    }
                    cJSON_Delete(json);
                }
            }
            break;
            
        default:
            break;
    }
}

// Инициализация MQTT
void mqtt_init(void)
{
    // MQTT клиент будет инициализирован при необходимости
    // Для реального использования раскомментируйте и настройте
    ESP_LOGI(TAG, "MQTT init skipped - configure broker in code");
}

// Публикация данных в MQTT
void mqtt_publish_data(const char *subtopic, const char *data)
{
    if (mqtt_connected && mqtt_client != NULL) {
        char topic[128];
        snprintf(topic, sizeof(topic), "%s/%s", mqtt_topic_base, subtopic);
        
        esp_mqtt_client_publish(mqtt_client, topic, data, strlen(data), 0, 0);
        ESP_LOGD(TAG, "Published to %s: %s", topic, data);
    }
}

// Публикация данных Modbus RTU
void mqtt_publish_modbus_data(uint8_t *data, int len, uint8_t address, uint8_t function)
{
    if (!mqtt_connected) return;
    
    // Формируем JSON
    cJSON *json = cJSON_CreateObject();
    cJSON_AddNumberToObject(json, "address", address);
    cJSON_AddNumberToObject(json, "function", function);
    
    // Добавляем данные как hex строку
    char hex_str[512] = {0};
    for (int i = 0; i < len; i++) {
        sprintf(hex_str + i * 2, "%02X", data[i]);
    }
    cJSON_AddStringToObject(json, "data_hex", hex_str);
    
    // Добавляем сырые данные как массив
    cJSON *data_array = cJSON_CreateIntArray((int*)data, len);
    cJSON_AddItemToObject(json, "data_raw", data_array);
    
    char *json_str = cJSON_PrintUnformatted(json);
    mqtt_publish_data("modbus/data", json_str);
    
    free(json_str);
    cJSON_Delete(json);
}

// Задача мониторинга и публикации
void mqtt_monitoring_task(void *pvParameters)
{
    // Пример: периодическая публикация состояния
    while (1) {
        vTaskDelay(5000 / portTICK_PERIOD_MS); // Каждые 5 секунд
        
        if (mqtt_connected) {
            // Публикация статуса
            cJSON *status = cJSON_CreateObject();
            cJSON_AddStringToObject(status, "device", "ESP32-RS485-Converter");
            cJSON_AddStringToObject(status, "interface", rs485_mode ? "RS485" : "RS232");
            cJSON_AddNumberToObject(status, "tcp_clients", tcp_client_count);
            cJSON_AddBoolToObject(status, "mqtt_connected", mqtt_connected);
            
            char *status_str = cJSON_PrintUnformatted(status);
            mqtt_publish_data("status", status_str);
            
            free(status_str);
            cJSON_Delete(status);
        }
    }
}

// Инициализация MQTT Modbus
void mqtt_modbus_init(void)
{
    mqtt_init();
    xTaskCreate(mqtt_monitoring_task, "mqtt_monitor", 4096, NULL, 5, NULL);
}