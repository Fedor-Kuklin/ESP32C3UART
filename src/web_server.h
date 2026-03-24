#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <stdint.h>

#ifndef TCP_MAX_CLIENTS
#define TCP_MAX_CLIENTS 4
#endif

extern int tcp_clients[TCP_MAX_CLIENTS];
extern int tcp_client_count;

// Инициализация веб-сервера
void web_server_init(void);

// Добавляет запись в веб-лог UART (направление "TX" или "RX")
// Должно вызываться из других модулей для отображения в UI
void web_uart_log_add(const char *direction, const uint8_t *data, int len);

// Возвращает текущие настройки порта (копирует в переданную структуру).
// Возвращает true если успешно, false если не удалось.
bool web_get_port_settings(uint32_t *baud, int *data_bits, char *parity, size_t parity_len, int *stop_bits, bool *rtscts);

#endif // WEB_SERVER_H