#ifndef UART_COMM_H
#define UART_COMM_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"

// Инициализация UART comm (создаёт очередь и задачу TX)
bool uart_comm_init(void);

// Неблокирующая отправка данных через UART (копирует данные во внутренний буфер и ставит в очередь).
// wait_ticks позволяет задать сколько ждать при попытке поставить в очередь.
// Если out_id не NULL, туда запишется уникальный идентификатор отправки.
// Возвращает true при успехе, false если очередь заполнена.
bool uart_send_data(const uint8_t *data, size_t len, TickType_t wait_ticks, uint32_t *out_id);

// Получить идентификатор последней отправки (для логирования/сопоставления ответов)
uint32_t uart_comm_get_last_tx_id(void);

// Возвращает true, если сейчас идёт передача (DE=1 и байты ещё идут), используется для координации с задачей чтения
bool uart_comm_is_tx_active(void);

// Прочитать доступные данные из UART в буфер (неблокирующее чтение)
// Возвращает количество прочитанных байт
size_t uart_read_data(uint8_t *buf, size_t max_len);

#endif // UART_COMM_H
