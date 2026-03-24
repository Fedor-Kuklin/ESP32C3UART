#ifndef MODBUS_SCANNER_H
#define MODBUS_SCANNER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// Структура для найденного устройства
typedef struct {
    uint8_t address;        // Адрес устройства (1-247)
    uint8_t function_code;  // Функция которая ответила (1-4 для чтения)
    uint32_t response_time; // Время ответа в мс
} modbus_device_t;

// Структура конфигурации сканера
typedef struct {
    uint32_t baudrate;      // Скорость UART (9600, 19200 и т.д.)
    uint8_t data_bits;      // 7 или 8
    const char *parity;     // "none", "even", "odd"
    uint8_t stop_bits;      // 1 или 2
    
    uint8_t start_address;  // Начальный адрес для сканирования
    uint8_t end_address;    // Конечный адрес для сканирования
    uint8_t function_code;  // Функция Modbus RTU для опроса (3 по умолчанию)
    
    uint16_t timeout_ms;    // Таймаут ожидания ответа
    uint8_t retries;        // Количество повторов при отсутствии ответа
} modbus_scanner_config_t;

// Получить структуру с дефолтной конфигурацией
modbus_scanner_config_t modbus_scanner_get_default_config(void);

// Запустить сканирование Modbus устройств
// Возвращает количество найденных устройств
// found_devices должен быть буфер на 247 устройств (размер массива)
int modbus_scanner_scan(const modbus_scanner_config_t *config, 
                       modbus_device_t *found_devices);

// Асинхронный запуск сканирования в отдельной задаче (не блокирует вызывающий поток).
// Возвращает true если сканирование успешно запущено, false если уже идёт или произошла ошибка.
bool modbus_scanner_start(const modbus_scanner_config_t *config);

// Получить последние найденные устройства (из внутреннего буфера)
// Возвращает количество найденных устройств
int modbus_scanner_get_last_results(modbus_device_t *devices, int max_count);

// Получить статус сканирования
// Возвращает true если сканирование в процессе
bool modbus_scanner_is_scanning(void);

// Получить текущий прогресс сканирования (0-100%)
uint8_t modbus_scanner_get_progress(void);

#endif // MODBUS_SCANNER_H
