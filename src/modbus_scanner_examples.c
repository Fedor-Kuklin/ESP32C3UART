/**
 * Пример использования Modbus Scanner
 * 
 * Этот файл содержит примеры использования функций сканирования Modbus устройств
 * Для использования раскомментируйте нужный пример и интегрируйте в main.c
 */

#include <stdio.h>
#include "modbus_scanner.h"
#include "esp_log.h"

static const char *TAG = "ModbusScannerExample";

/**
 * Пример 1: Базовое сканирование с параметрами по умолчанию
 * 
 * Сканирует адреса 1-247 на скорости 9600 бод, функция 3
 */
void example_basic_scan(void)
{
    ESP_LOGI(TAG, "=== Пример 1: Базовое сканирование ===");
    
    // Получаем конфигурацию по умолчанию
    modbus_scanner_config_t config = modbus_scanner_get_default_config();
    
    // Выделяем буфер для результатов
    modbus_device_t devices[247];
    
    // Запускаем сканирование
    ESP_LOGI(TAG, "Начинаю сканирование...");
    int found = modbus_scanner_scan(&config, devices);
    
    // Выводим результаты
    ESP_LOGI(TAG, "Найдено %d устройств", found);
    for (int i = 0; i < found; i++) {
        ESP_LOGI(TAG, "  Адрес: %d, Функция: %d, Время ответа: %lu мс",
                 devices[i].address, 
                 devices[i].function_code,
                 devices[i].response_time);
    }
}

/**
 * Пример 2: Сканирование на повышенной скорости
 * 
 * Сканирует адреса 1-50 на скорости 19200 бод
 */
void example_fast_scan(void)
{
    ESP_LOGI(TAG, "=== Пример 2: Быстрое сканирование ===");
    
    modbus_scanner_config_t config = modbus_scanner_get_default_config();
    
    // Модифицируем конфигурацию для повышенной скорости
    config.baudrate = 19200;        // Увеличиваем скорость
    config.start_address = 1;
    config.end_address = 50;        // Сканируем только первые 50 адресов
    config.timeout_ms = 300;        // Уменьшаем таймаут для ускорения
    config.retries = 1;             // Одна попытка вместо двух
    
    modbus_device_t devices[247];
    
    ESP_LOGI(TAG, "Сканирование адресов %d-%d на скорости %u бод",
             config.start_address, config.end_address, config.baudrate);
    
    int found = modbus_scanner_scan(&config, devices);
    
    ESP_LOGI(TAG, "Найдено %d устройств", found);
    for (int i = 0; i < found; i++) {
        ESP_LOGI(TAG, "  Адрес: %d, Время ответа: %lu мс",
                 devices[i].address, 
                 devices[i].response_time);
    }
}

/**
 * Пример 3: Сканирование с нестандартными параметрами UART
 * 
 * 8 бит данных, паритет Even, 1 стоп-бит, скорость 57600 бод
 */
void example_custom_uart_scan(void)
{
    ESP_LOGI(TAG, "=== Пример 3: Сканирование с нестандартными параметрами ===");
    
    modbus_scanner_config_t config = modbus_scanner_get_default_config();
    
    // Устанавливаем нестандартные параметры UART
    config.baudrate = 57600;        // Высокая скорость
    config.data_bits = 8;           // 8 бит данных
    config.parity = "even";         // Чётный паритет
    config.stop_bits = 1;           // 1 стоп-бит
    
    // Остальные параметры сканирования
    config.start_address = 1;
    config.end_address = 100;
    config.function_code = 4;       // Функция 4: Read Input Registers
    config.timeout_ms = 250;
    
    modbus_device_t devices[247];
    
    ESP_LOGI(TAG, "UART: baud=%u, data_bits=%d, parity=%s, stop_bits=%d",
             config.baudrate, config.data_bits, config.parity, config.stop_bits);
    
    int found = modbus_scanner_scan(&config, devices);
    
    ESP_LOGI(TAG, "Найдено %d устройств на адресах:", found);
    for (int i = 0; i < found; i++) {
        ESP_LOGI(TAG, "  - %d (функция %d)", 
                 devices[i].address, 
                 devices[i].function_code);
    }
}

/**
 * Пример 4: Узконаправленное сканирование конкретного диапазона
 * 
 * Сканирует только адреса 1-10 с большим таймаутом для надёжности
 */
void example_narrow_range_scan(void)
{
    ESP_LOGI(TAG, "=== Пример 4: Узконаправленное сканирование ===");
    
    modbus_scanner_config_t config = modbus_scanner_get_default_config();
    
    // Узкий диапазон адресов
    config.start_address = 1;
    config.end_address = 10;
    config.timeout_ms = 1000;       // Большой таймаут для надёжности
    config.retries = 3;             // Несколько повторов
    
    modbus_device_t devices[247];
    
    ESP_LOGI(TAG, "Точное сканирование адресов %d-%d",
             config.start_address, config.end_address);
    
    int found = modbus_scanner_scan(&config, devices);
    
    if (found > 0) {
        ESP_LOGI(TAG, "Найденные устройства:");
        for (int i = 0; i < found; i++) {
            ESP_LOGI(TAG, "  Адрес %d: %lu мс",
                     devices[i].address,
                     devices[i].response_time);
        }
    } else {
        ESP_LOGW(TAG, "Устройства не найдены");
    }
}

/**
 * Пример 5: Использование с более высокой скоростью (115200 бод)
 * 
 * Для современных устройств с поддержкой высоких скоростей
 */
void example_high_speed_scan(void)
{
    ESP_LOGI(TAG, "=== Пример 5: Сканирование на максимальной скорости ===");
    
    modbus_scanner_config_t config = modbus_scanner_get_default_config();
    
    // Максимальная скорость
    config.baudrate = 115200;
    config.start_address = 1;
    config.end_address = 247;
    config.timeout_ms = 200;        // Меньше таймаут, т.к. передача быстрая
    config.retries = 1;
    
    modbus_device_t devices[247];
    
    ESP_LOGI(TAG, "Сканирование на скорости %u бод (максимум)", config.baudrate);
    
    int found = modbus_scanner_scan(&config, devices);
    
    // Вывод краткой статистики
    if (found > 0) {
        uint32_t min_time = devices[0].response_time;
        uint32_t max_time = devices[0].response_time;
        
        for (int i = 1; i < found; i++) {
            if (devices[i].response_time < min_time) 
                min_time = devices[i].response_time;
            if (devices[i].response_time > max_time) 
                max_time = devices[i].response_time;
        }
        
        ESP_LOGI(TAG, "Результаты:");
        ESP_LOGI(TAG, "  Найдено устройств: %d", found);
        ESP_LOGI(TAG, "  Min время ответа: %lu мс", min_time);
        ESP_LOGI(TAG, "  Max время ответа: %lu мс", max_time);
        ESP_LOGI(TAG, "  Адреса: ", found);
        for (int i = 0; i < found; i++) {
            if (i > 0) ESP_LOGI(TAG, ", ");
            ESP_LOGI(TAG, "%d", devices[i].address);
        }
    } else {
        ESP_LOGW(TAG, "Устройства не найдены");
    }
}

/**
 * Пример 6: Получение последних результатов сканирования
 */
void example_get_last_results(void)
{
    ESP_LOGI(TAG, "=== Пример 6: Получение последних результатов ===");
    
    // После запуска сканирования можно получить последние результаты
    modbus_device_t devices[247];
    
    int found = modbus_scanner_get_last_results(devices, 247);
    
    ESP_LOGI(TAG, "Последние результаты сканирования: %d устройств", found);
    
    for (int i = 0; i < found; i++) {
        ESP_LOGI(TAG, "  [%d] Адрес: %d, Функция: %d, Время: %lu мс",
                 i + 1,
                 devices[i].address,
                 devices[i].function_code,
                 devices[i].response_time);
    }
}

/**
 * Пример 7: Проверка статуса сканирования
 */
void example_check_status(void)
{
    ESP_LOGI(TAG, "=== Пример 7: Проверка статуса ===");
    
    // Проверяем, идёт ли сканирование
    bool scanning = modbus_scanner_is_scanning();
    uint8_t progress = modbus_scanner_get_progress();
    
    if (scanning) {
        ESP_LOGI(TAG, "Сканирование в процессе: %d%%", progress);
    } else {
        ESP_LOGI(TAG, "Сканирование завершено на 100%%");
    }
}

/**
 * Главная функция примеров
 * Раскомментируйте нужный пример для использования
 */
void modbus_scanner_examples_run(void)
{
    ESP_LOGI(TAG, "=== Примеры использования Modbus Scanner ===\n");
    
    // Раскомментируйте нужный пример:
    example_basic_scan();
    // example_fast_scan();
    // example_custom_uart_scan();
    // example_narrow_range_scan();
    // example_high_speed_scan();
    // example_get_last_results();
    // example_check_status();
}

/*
 * Интеграция в main.c:
 * 
 * 1. Включить заголовок:
 *    #include "modbus_scanner.h"
 * 
 * 2. Вызвать в нужный момент (например, после инициализации UART):
 *    modbus_scanner_examples_run();
 * 
 * Или вызвать конкретный пример:
 *    example_basic_scan();
 */
