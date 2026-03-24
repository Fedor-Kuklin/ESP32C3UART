# Modbus Scanner - Сканер устройств Modbus RTU

## Описание

Модуль `modbus_scanner` предназначен для автоматического поиска устройств Modbus RTU, подключенных к последовательному порту. Он позволяет:

- Выбрать параметры UART (скорость, биты данных, паритет, стоп-биты)
- Задать диапазон адресов устройств для сканирования (1-247)
- Выбрать функцию Modbus для опроса (обычно функция 3 - Read Holding Registers)
- Получить список найденных устройств с информацией об их адресах и времени ответа

## API

### Структуры данных

#### `modbus_device_t`
Информация о найденном устройстве:
```c
typedef struct {
    uint8_t address;        // Адрес устройства (1-247)
    uint8_t function_code;  // Функция которая ответила
    uint32_t response_time; // Время ответа в мс
} modbus_device_t;
```

#### `modbus_scanner_config_t`
Конфигурация для сканирования:
```c
typedef struct {
    uint32_t baudrate;      // Скорость UART (9600, 19200, 38400, 57600, 115200)
    uint8_t data_bits;      // 7 или 8
    const char *parity;     // "none", "even", "odd"
    uint8_t stop_bits;      // 1 или 2
    
    uint8_t start_address;  // Начальный адрес для сканирования
    uint8_t end_address;    // Конечный адрес для сканирования
    uint8_t function_code;  // Функция Modbus RTU (1-4 для чтения)
    
    uint16_t timeout_ms;    // Таймаут ожидания ответа в мс
    uint8_t retries;        // Количество повторов при отсутствии ответа
} modbus_scanner_config_t;
```

### Функции

#### `modbus_scanner_config_t modbus_scanner_get_default_config(void)`
Получить конфигурацию по умолчанию:
- baudrate: 9600
- data_bits: 8
- parity: "none"
- stop_bits: 1
- start_address: 1
- end_address: 247
- function_code: 3 (Read Holding Registers)
- timeout_ms: 500
- retries: 2

#### `int modbus_scanner_scan(const modbus_scanner_config_t *config, modbus_device_t *found_devices)`
Запустить сканирование Modbus устройств.

**Параметры:**
- `config` - указатель на структуру конфигурации
- `found_devices` - буфер для сохранения найденных устройств (должен быть размером минимум 247 элементов)

**Возвращает:** Количество найденных устройств

**Примечание:** Функция синхронная и может занять продолжительное время в зависимости от диапазона адресов и таймаутов.

#### `int modbus_scanner_get_last_results(modbus_device_t *devices, int max_count)`
Получить последние результаты сканирования.

**Параметры:**
- `devices` - буфер для копирования результатов
- `max_count` - максимальное количество устройств для копирования

**Возвращает:** Количество скопированных устройств

#### `bool modbus_scanner_is_scanning(void)`
Проверить, идёт ли сканирование в данный момент.

**Возвращает:** `true` если сканирование в процессе, `false` в противном случае

#### `uint8_t modbus_scanner_get_progress(void)`
Получить текущий прогресс сканирования.

**Возвращает:** Прогресс от 0 до 100 (%)

## Использование из веб-интерфейса

### REST API

#### POST `/api/modbus_scan_start`
Запустить сканирование с указанными параметрами.

**Request body (JSON):**
```json
{
  "baud": 9600,
  "data_bits": 8,
  "parity": "none",
  "stop_bits": 1,
  "start_address": 1,
  "end_address": 247,
  "function": 3,
  "timeout": 500,
  "retries": 2
}
```

**Response (JSON):**
```json
{
  "found": 3,
  "devices": [
    {
      "address": 1,
      "function": 3,
      "response_time_ms": 45
    },
    {
      "address": 5,
      "function": 3,
      "response_time_ms": 52
    },
    {
      "address": 10,
      "function": 3,
      "response_time_ms": 48
    }
  ]
}
```

#### GET `/api/modbus_scan_status`
Получить статус текущего или последнего сканирования.

**Response (JSON):**
```json
{
  "scanning": false,
  "progress": 100,
  "found": 3,
  "devices": [
    {
      "address": 1,
      "function": 3,
      "response_time_ms": 45
    },
    ...
  ]
}
```

## Примеры использования

### Пример 1: Базовое сканирование
```c
#include "modbus_scanner.h"

// Получить конфигурацию по умолчанию
modbus_scanner_config_t config = modbus_scanner_get_default_config();

// Модифицировать параметры если нужно
config.baudrate = 19200;
config.start_address = 1;
config.end_address = 10;  // Сканируем только адреса 1-10
config.timeout_ms = 300;

// Выделить буфер для результатов
modbus_device_t devices[247];

// Запустить сканирование
int found = modbus_scanner_scan(&config, devices);

// Обработать результаты
for (int i = 0; i < found; i++) {
    printf("Found device at address %d, response time: %lu ms\n", 
           devices[i].address, devices[i].response_time);
}
```

### Пример 2: Сканирование в веб-интерфейсе

Откройте страницу `/monitor` в браузере и найдите раздел "Сканирование Modbus":

1. Укажите диапазон адресов (1-247)
2. Выберите функцию Modbus (обычно 3 для регистров)
3. Установите таймаут ожидания ответа
4. Нажмите "Начать сканирование"
5. Дождитесь завершения и получите список найденных устройств

## Особенности

- **CRC16 Modbus RTU** - полная поддержка вычисления и проверки контрольной суммы
- **Параметризуемые UART настройки** - полная поддержка различных конфигураций последовательного портаз
- **Повторные попытки** - возможность повторного опроса при отсутствии ответа
- **Таймауты** - гибкие настройки таймаутов для разных скоростей передачи
- **Логирование** - интеграция с веб-монитором для просмотра отправляемых и получаемых данных

## Технические детали

### Протокол Modbus RTU
- Используются функции для чтения: 1, 2, 3, 4
- Формат запроса: [ADDRESS][FUNCTION][START_H][START_L][QTY_H][QTY_L][CRC_L][CRC_H]
- Проверка ответа включает валидацию CRC16 и соответствия адреса/функции

### Временные затраты
Время сканирования зависит от:
- Количества адресов в диапазоне
- Таймаута ожидания ответа
- Скорости UART (более высокие скорости = меньше времени на передачу)

Пример: сканирование диапазона 1-247 с таймаутом 500мс на скорости 9600 займет примерно 2-3 минуты.

## Ограничения

- Максимум 247 устройств (стандартное ограничение Modbus)
- Сканирование синхронное (блокирует выполнение)
- Работает только с Modbus RTU (не TCP)
- Требует наличия настроенного UART модуля
