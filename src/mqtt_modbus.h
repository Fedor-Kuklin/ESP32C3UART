#ifndef MQTT_MODBUS_H
#define MQTT_MODBUS_H

#include <stdint.h>
#include <stdbool.h>

// Конфигурация
#define RS485_DE_RE_PIN    10
#define MUX_SEL_PIN        9
#define UART_PORT_NUM      UART_NUM_0

// Структура для Modbus RTU запроса
typedef struct {
    uint8_t address;
    uint8_t function;
    uint16_t start_address;
    uint16_t quantity;
    uint8_t data[256];
    int data_len;
} modbus_rtu_request_t;

// Глобальные переменные (для совместимости)
extern int tcp_client_count;
extern bool rs485_mode;
extern bool mqtt_connected;
// Инициализация MQTT Modbus
void mqtt_modbus_init(void);

// Публикация данных
void mqtt_publish_data(const char *subtopic, const char *data);
void mqtt_publish_modbus_data(uint8_t *data, int len, uint8_t address, uint8_t function);

// Отправка Modbus RTU запроса
int send_modbus_rtu_request(void *req);

#endif // MQTT_MODBUS_H