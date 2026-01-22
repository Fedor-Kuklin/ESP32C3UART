#ifndef MODBUS_TCP_H
#define MODBUS_TCP_H

#include <stdint.h>

// Инициализация Modbus TCP
void modbus_tcp_init(void);

// Функции для обновления регистров
void modbus_update_holding_register(int address, uint16_t value);
void modbus_update_input_register(int address, uint16_t value);
void modbus_update_coil(int address, uint8_t value);
void modbus_update_discrete_input(int address, uint8_t value);

// Задача Modbus TCP сервера
void modbus_tcp_server_task(void *pvParameters);

#endif // MODBUS_TCP_H