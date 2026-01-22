# ESP32 WiFi to RS485/RS232 Converter

Проект реализует преобразователь интерфейса WiFi to RS485/RS232 на базе ESP32 (NodeMCU-32S или ESP32-C3 Super Mini) с поддержкой прозрачного COM-порта, Modbus TCP, Modbus RTU + MQTT и веб-интерфейса.

## Аппаратное подключение

### UART0 (для ESP32-C3)
- **TX**: GPIO 20
- **RX**: GPIO 21
- **RTS**: GPIO 7
- **CTS**: GPIO 8

### RS485/RS232
- **RS485 DE/RE**: GPIO 10
- **Мультиплексор (IN1/IN2)**: GPIO 9

## Функционал

### 1. Прозрачный COM-порт (TCP → UART)
- TCP сервер на порту **5000**
- Поддержка до 4 одновременных клиентов
- Бидирекциональная передача данных
- Автоматическое управление DE/RE для RS485

### 2. Modbus TCP
- Сервер на порту **502**
- Поддержка основных функций:
  - 0x01/0x02: Чтение дискретных входов/выходов
  - 0x03/0x04: Чтение регистров
  - 0x05/0x06: Запись одиночного регистра
  - 0x0F/0x10: Запись множества регистров
- Регистры хранятся в памяти (holding/input/coils)

### 3. Modbus RTU + MQTT
- MQTT клиент (пример: test.mosquitto.org:1883)
- Топики:
  - `esp32/rs485/commands/*` - команды управления
  - `esp32/rs485/modbus/*` - Modbus RTU запросы
  - `esp32/rs485/uart/rx` - данные от UART
  - `esp32/rs485/uart/tx` - данные в UART
  - `esp32/rs485/status` - статус устройства
- JSON формат сообщений

### 4. Веб-интерфейс (HTTP)
- Порт **80**
- Статус устройства
- Управление интерфейсом (RS485/RS232)
- Настройка скорости UART
- Отправка Modbus RTU запросов
- Мониторинг данных в реальном времени

## Режимы работы

### RS485 режим
- GPIO 4 = HIGH
- GPIO 2 управляет DE/RE:
  - HIGH: TX (передача)
  - LOW: RX (прием)

### RS232 режим
- GPIO 4 = LOW
- GPIO 2 не используется

## Конфигурация WiFi

В файле `src/main.c` измените:
```c
wifi_config_t wifi_config = {
    .sta = {
        .ssid = "Your_SSID",
        .password = "Your_PASSWORD",
    },
};
```

## Сборка и прошивка

```bash
# Установка зависимостей
pio run

# Загрузка на ESP32
pio run -t upload

# Мониторинг порта
pio device monitor -b 115200
```

## Использование

### TCP клиент (прозрачный режим)
```bash
# Подключение к ESP32
nc <IP_ESP32> 5000
```

### Modbus TCP
Используйте любой Modbus TCP клиент (например, QModMaster) с адресом ESP32 и портом 502.

### MQTT
```bash
# Подключение к брокеру
mosquitto_sub -h test.mosquitto.org -t "esp32/rs485/#"

# Отправка команды
mosquitto_pub -h test.mosquitto.org -t "esp32/rs485/commands/set" -m '{"command":"set_interface","mode":"rs485"}'
```

### Веб-интерфейс
Откройте в браузере: `http://<IP_ESP32>/`

## API

### GET /api/status
Возвращает JSON с текущим статусом.

### POST /api/interface
```json
{"mode": "rs485"} // или "rs232"
```

### POST /api/baud
```json
{"baud": 115200}
```

### POST /api/modbus
```json
{"address": 1, "function": 3, "start_address": 0, "quantity": 1}
```

## Примечания

- Для работы MQTT требуется подключение к интернету
- HTTPS не реализован из-за ограничений ESP-IDF (используется HTTP)
- Для промышленного использования рекомендуется добавить аутентификацию
- Поддержка OTA обновления может быть добавлена при необходимости

## Структура проекта

```
src/
├── main.c           # Основной файл, инициализация всех модулей
├── modbus_tcp.c     # Modbus TCP сервер
├── modbus_tcp.h     # Заголовок Modbus TCP
├── mqtt_modbus.c    # MQTT клиент + Modbus RTU
├── mqtt_modbus.h    # Заголовок MQTT Modbus
├── web_server.c     # Веб-сервер
└── web_server.h     # Заголовок веб-сервера
```

## Отладка

Включите отладку в `menuconfig`:
- `Component config → Log output → Default log level → Debug`
- Подключитесь к UART0 (GPIO 1/3) для просмотра логов

## Поддерживаемые платформы

- ESP32 (NodeMCU-32S)
- ESP32-S2/S3 (с небольшими изменениями)
- ESP32-C3 (с небольшими изменениями)