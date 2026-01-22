#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#include "modbus_tcp.h"

static const char *TAG = "ModbusTCP";

// Modbus TCP функции
#define MODBUS_READ_COILS              0x01
#define MODBUS_READ_DISCRETE_INPUTS    0x02
#define MODBUS_READ_HOLDING_REGISTERS  0x03
#define MODBUS_READ_INPUT_REGISTERS    0x04
#define MODBUS_WRITE_SINGLE_COIL       0x05
#define MODBUS_WRITE_SINGLE_REGISTER   0x06
#define MODBUS_WRITE_MULTIPLE_COILS    0x0F
#define MODBUS_WRITE_MULTIPLE_REGISTERS 0x10

// Глобальные переменные
static uint16_t holding_registers[100];
static uint16_t input_registers[100];
static uint8_t coils[100];
static uint8_t discrete_inputs[100];

// Создание Modbus TCP ответа
int modbus_tcp_create_response(uint8_t *request, uint8_t *response, int response_len)
{
    // Копируем заголовок
    memcpy(response, request, 6);
    
    // Устанавливаем длину данных
    response[5] = response_len - 6;
    
    return response_len;
}

// Обработка Modbus TCP запроса
int process_modbus_tcp_request(uint8_t *request, int req_len, uint8_t *response)
{
    if (req_len < 8) return 0; // Минимальная длина запроса
    
    uint8_t function_code = request[7];
    uint16_t start_address = (request[8] << 8) | request[9];
    uint16_t quantity = (request[10] << 8) | request[11];
    
    int response_len = 0;
    
    switch (function_code) {
        case MODBUS_READ_HOLDING_REGISTERS: {
            if (start_address + quantity > 100) {
                // Exception: Illegal data address
                response_len = 9;
                memcpy(response, request, 6);
                response[6] = 0x80 + function_code;
                response[7] = 0x02; // Illegal data address
                response[8] = 0x00;
            } else {
                response_len = 9 + quantity * 2;
                modbus_tcp_create_response(request, response, response_len);
                response[7] = function_code;
                response[8] = quantity * 2;
                
                for (int i = 0; i < quantity; i++) {
                    response[9 + i * 2] = holding_registers[start_address + i] >> 8;
                    response[10 + i * 2] = holding_registers[start_address + i] & 0xFF;
                }
            }
            break;
        }
        
        case MODBUS_READ_INPUT_REGISTERS: {
            if (start_address + quantity > 100) {
                response_len = 9;
                memcpy(response, request, 6);
                response[6] = 0x80 + function_code;
                response[7] = 0x02;
                response[8] = 0x00;
            } else {
                response_len = 9 + quantity * 2;
                modbus_tcp_create_response(request, response, response_len);
                response[7] = function_code;
                response[8] = quantity * 2;
                
                for (int i = 0; i < quantity; i++) {
                    response[9 + i * 2] = input_registers[start_address + i] >> 8;
                    response[10 + i * 2] = input_registers[start_address + i] & 0xFF;
                }
            }
            break;
        }
        
        case MODBUS_WRITE_SINGLE_REGISTER: {
            if (start_address >= 100) {
                response_len = 9;
                memcpy(response, request, 6);
                response[6] = 0x80 + function_code;
                response[7] = 0x02;
                response[8] = 0x00;
            } else {
                uint16_t value = (request[10] << 8) | request[11];
                holding_registers[start_address] = value;
                
                response_len = 12;
                memcpy(response, request, 12); // Echo request
                
                ESP_LOGI(TAG, "Write holding register[%d] = %d", start_address, value);
            }
            break;
        }
        
        case MODBUS_READ_COILS: {
            if (start_address + quantity > 100) {
                response_len = 9;
                memcpy(response, request, 6);
                response[6] = 0x80 + function_code;
                response[7] = 0x02;
                response[8] = 0x00;
            } else {
                int byte_count = (quantity + 7) / 8;
                response_len = 9 + byte_count;
                modbus_tcp_create_response(request, response, response_len);
                response[7] = function_code;
                response[8] = byte_count;
                
                for (int i = 0; i < byte_count; i++) {
                    uint8_t byte = 0;
                    for (int j = 0; j < 8; j++) {
                        int bit_index = start_address + i * 8 + j;
                        if (bit_index < start_address + quantity) {
                            byte |= (coils[bit_index] & 0x01) << j;
                        }
                    }
                    response[9 + i] = byte;
                }
            }
            break;
        }
        
        case MODBUS_WRITE_SINGLE_COIL: {
            if (start_address >= 100) {
                response_len = 9;
                memcpy(response, request, 6);
                response[6] = 0x80 + function_code;
                response[7] = 0x02;
                response[8] = 0x00;
            } else {
                uint16_t value = (request[10] << 8) | request[11];
                coils[start_address] = (value == 0xFF00) ? 1 : 0;
                
                response_len = 12;
                memcpy(response, request, 12);
                
                ESP_LOGI(TAG, "Write coil[%d] = %d", start_address, coils[start_address]);
            }
            break;
        }
        
        default: {
            // Unsupported function code
            response_len = 9;
            memcpy(response, request, 6);
            response[6] = 0x80 + function_code;
            response[7] = 0x01; // Illegal function
            response[8] = 0x00;
            break;
        }
    }
    
    return response_len;
}

// Задача Modbus TCP сервера
void modbus_tcp_server_task(void *pvParameters)
{
    struct sockaddr_in server_addr, client_addr;
    socklen_t client_addr_len = sizeof(client_addr);
    int server_sock, client_sock;
    uint8_t request[256];
    uint8_t response[512];
    
    // Создание сокета
    server_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (server_sock < 0) {
        ESP_LOGE(TAG, "Unable to create socket");
        vTaskDelete(NULL);
    }
    
    int opt = 1;
    setsockopt(server_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port = htons(502); // Modbus TCP порт
    
    if (bind(server_sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        ESP_LOGE(TAG, "Socket unable to bind");
        close(server_sock);
        vTaskDelete(NULL);
    }
    
    if (listen(server_sock, 1) < 0) {
        ESP_LOGE(TAG, "Socket unable to listen");
        close(server_sock);
        vTaskDelete(NULL);
    }
    
    ESP_LOGI(TAG, "Modbus TCP server started on port 502");
    
    while (1) {
        client_sock = accept(server_sock, (struct sockaddr *)&client_addr, &client_addr_len);
        
        if (client_sock < 0) {
            ESP_LOGE(TAG, "Unable to accept connection");
            continue;
        }
        
        ESP_LOGI(TAG, "Modbus TCP client connected");
        
        while (1) {
            int len = recv(client_sock, request, sizeof(request), 0);
            
            if (len > 0) {
                ESP_LOG_BUFFER_HEXDUMP(TAG, request, len, ESP_LOG_VERBOSE);
                
                int response_len = process_modbus_tcp_request(request, len, response);
                
                if (response_len > 0) {
                    send(client_sock, response, response_len, 0);
                    ESP_LOG_BUFFER_HEXDUMP(TAG, response, response_len, ESP_LOG_VERBOSE);
                }
            } else if (len == 0) {
                ESP_LOGI(TAG, "Modbus TCP client disconnected");
                break;
            } else {
                if (errno != EAGAIN && errno != EWOULDBLOCK) {
                    ESP_LOGE(TAG, "Modbus TCP receive error");
                    break;
                }
            }
        }
        
        close(client_sock);
    }
}

// Инициализация Modbus TCP
void modbus_tcp_init(void)
{
    // Инициализация регистров
    for (int i = 0; i < 100; i++) {
        holding_registers[i] = 0;
        input_registers[i] = 0;
        coils[i] = 0;
        discrete_inputs[i] = 0;
    }
    
    // Запуск сервера
    xTaskCreate(modbus_tcp_server_task, "modbus_tcp", 4096, NULL, 5, NULL);
}

// Функции для обновления регистров
void modbus_update_holding_register(int address, uint16_t value)
{
    if (address >= 0 && address < 100) {
        holding_registers[address] = value;
    }
}

void modbus_update_input_register(int address, uint16_t value)
{
    if (address >= 0 && address < 100) {
        input_registers[address] = value;
    }
}

void modbus_update_coil(int address, uint8_t value)
{
    if (address >= 0 && address < 100) {
        coils[address] = value ? 1 : 0;
    }
}

void modbus_update_discrete_input(int address, uint8_t value)
{
    if (address >= 0 && address < 100) {
        discrete_inputs[address] = value ? 1 : 0;
    }
}