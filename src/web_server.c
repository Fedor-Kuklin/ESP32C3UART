#include <stdio.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "cJSON.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "lwip/sockets.h"  // required for getpeername

#include "web_server.h"
#include "mqtt_modbus.h"
#include "uart_comm.h"
#include "modbus_scanner.h"

// Глобальные переменные (объявления)
extern int tcp_client_count;
extern bool rs485_mode;
extern int tcp_clients[4];

#define RS485_DE_RE_PIN    10
#define MUX_SEL_PIN        4  // unified with main.c/mqtt_modbus.h
#define UART_PORT_NUM      UART_NUM_0

static const char *TAG = "WebServer";

// (объявления уже сделаны выше)

// Структура для логирования UART сообщений
#define UART_LOG_MAX_ENTRIES 50
#define UART_LOG_MAX_DATA_LEN 256

typedef struct {
    char timestamp[32];
    char direction[8];  // "TX" или "RX"
    char hex_data[UART_LOG_MAX_DATA_LEN * 2 + 1];
    int data_len;
} uart_log_entry_t;

typedef struct {
    uart_log_entry_t entries[UART_LOG_MAX_ENTRIES];
    int count;
    int last_index;
    portMUX_TYPE lock;
} uart_log_t;

static uart_log_t g_uart_log = {
    .count = 0,
    .last_index = 0,
    .lock = portMUX_INITIALIZER_UNLOCKED
};

// Флаг: включён ли монитор (собирать лог только когда открыт монитор)
static bool g_monitor_active = false;

// Функция добавления записи в лог UART
static void uart_log_add(const char *direction, const uint8_t *data, int len)
{
    if (len <= 0 || len > UART_LOG_MAX_DATA_LEN) return;

    // Если монитор не активен — не сохраняем лог
    if (!g_monitor_active) return;

    portENTER_CRITICAL(&g_uart_log.lock);

    int idx = g_uart_log.last_index;
    uart_log_entry_t *entry = &g_uart_log.entries[idx];

    // Форматируем время как ms from boot (без использования libc time())
    int64_t us = esp_timer_get_time();
    int64_t s = us / 1000000ULL;
    int ms = (us / 1000ULL) % 1000ULL;
    snprintf(entry->timestamp, sizeof(entry->timestamp), "%lld.%03d", (long long)s, ms);

    // Копируем направление
    entry->direction[0] = '\0';
    strncpy(entry->direction, direction, sizeof(entry->direction) - 1);

    // Преобразуем данные в HEX аккуратно, без наложений
    int pos = 0;
    int max = sizeof(entry->hex_data) - 1;
    for (int i = 0; i < len && pos + 2 <= max; i++) {
        int written = snprintf(entry->hex_data + pos, max - pos + 1, "%02X", data[i]);
        if (written < 0) break;
        pos += written;
        if (pos + 1 <= max) { // optional space separator
            entry->hex_data[pos++] = ' ';
        }
    }
    if (pos > 0 && entry->hex_data[pos-1] == ' ') pos--; // remove trailing space
    entry->hex_data[pos] = '\0';
    entry->data_len = len;

    // Переходим к следующей записи
    g_uart_log.last_index = (g_uart_log.last_index + 1) % UART_LOG_MAX_ENTRIES;
    if (g_uart_log.count < UART_LOG_MAX_ENTRIES) {
        g_uart_log.count++;
    }

    portEXIT_CRITICAL(&g_uart_log.lock);
}

// Экспортная обёртка для других модулей (UART таски) для записи в веб-лог
void web_uart_log_add(const char *direction, const uint8_t *data, int len)
{
    uart_log_add(direction, data, len);
}



// Текущее состояние параметров порта (отображаемое в UI)
typedef struct {
    uint32_t baud;
    int data_bits; // 7 or 8
    char parity[16]; // "none", "even", "odd"
    int stop_bits; // 1 or 2
    bool rtscts;
} port_settings_t;

static port_settings_t g_port_settings = {
    .baud = 9600,
    .data_bits = 8,
    .parity = "none",
    .stop_bits = 1,
    .rtscts = false
};

// Экспортная функция: получить текущие настройки порта
bool web_get_port_settings(uint32_t *baud, int *data_bits, char *parity, size_t parity_len, int *stop_bits, bool *rtscts)
{
    if (!baud || !data_bits || !parity || parity_len == 0 || !stop_bits || !rtscts) return false;
    // Копируем атомарно
    portENTER_CRITICAL(&g_uart_log.lock);
    *baud = g_port_settings.baud;
    *data_bits = g_port_settings.data_bits;
    strncpy(parity, g_port_settings.parity, parity_len - 1);
    parity[parity_len - 1] = '\0';
    *stop_bits = g_port_settings.stop_bits;
    *rtscts = g_port_settings.rtscts;
    portEXIT_CRITICAL(&g_uart_log.lock);
    return true;
}

// HTML страница управления
static const char html_page[] = 
"<!DOCTYPE html>"
"<html>"
"<head>"
"<meta charset=\"UTF-8\">"
"<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">"
"<title>ESP32 RS485/RS232 Converter</title>"
"<style>"
":root{--primary:#3498db;--success:#2ecc71;--danger:#e74c3c;--bg:#f0f0f0;--sidebar-bg:#2c3e50;--sidebar-color:#ecf0f1;--card-bg:#fff;--text-color:#333;}"
"*{box-sizing:border-box;}"
"body{font-family:Arial,Helvetica,sans-serif;margin:0;background:var(--bg);color:var(--text-color);}"
".app{display:flex;height:100vh;}"
".sidebar{width:220px;background:var(--sidebar-bg);color:var(--sidebar-color);padding:20px;}"
".sidebar h2{font-size:16px;margin:0 0 10px;}"
".nav{list-style:none;padding:0;margin:0;}"
".nav li{margin:8px 0;}"
".nav button{width:100%;text-align:left;padding:10px;border:none;background:transparent;color:inherit;cursor:pointer;border-radius:4px;transition:background-color .2s,transform .1s;}"
".nav button:hover{background:rgba(255,255,255,.05);transform:translateX(2px);}" 
".nav button.active{background:rgba(255,255,255,.08);}" 
".content{flex:1;padding:20px;overflow-y:auto;}"
".card{background:var(--card-bg);padding:15px;border-radius:8px;box-shadow:0 1px 3px rgba(0,0,0,.08);margin-bottom:15px;}"
"label{display:inline-block;width:140px;}"
"input,select,button{padding:8px;margin:4px 0;border-radius:4px;border:1px solid #ccc;font-size:14px;}"
"button{cursor:pointer;}"
"button.btn{display:inline-block;transition:background-color .2s,transform .1s;}"
"button.btn.primary{background:var(--primary);color:#fff;}"
"button.btn.success{background:var(--success);color:#fff;}"
"button.btn.danger{background:var(--danger);color:#fff;}"
"button.btn:hover{transform:translateY(-1px);}"
"button.btn:active{transform:scale(.98);}"
"#log{background:#000;color:#0f0;padding:10px;height:300px;overflow-y:scroll;font-family:monospace;font-size:12px;border-radius:4px;}"
".footer-actions{position:absolute;bottom:20px;left:20px;}"
"</style>"
"</head>"
"<body>"
"<div class=\"app\">"
"  <div class=\"sidebar\">"
"    <h2>Меню</h2>"
"    <ul class=\"nav\">"
"      <li><button id=\"nav-port\" onclick=\"showSection('port')\">Настройки порта</button></li>"
"      <li><button id=\"nav-wifi\" onclick=\"showSection('wifi')\">Настройки Wi-Fi</button></li>"
"      <li><button id=\"nav-status\" onclick=\"showSection('status')\">Статус</button></li>"
"      <li><button id=\"nav-monitor\" onclick=\"location.href='/monitor'\">Монитор</button></li>"
"    </ul>"
"    <div class=\"footer-actions\">"
"      <button class=\"btn success\" onclick=\"saveConfig()\">Сохранить</button>"
"      <button class=\"btn danger\" onclick=\"rebootDevice()\">Перезагрузить</button>"
"    </div>"
"  </div>"
"  <div class=\"content\">"
"    <h1>ESP32 RS485/RS232 Converter</h1>"
"    <div id=\"section-port\" class=\"card\">"
"      <h3>Настройки порта</h3>"
"      <div>"
"        <label>Интерфейс:</label>"
"        <button class=\"btn primary\" onclick=\"setInterface('rs485')\">RS485</button>"
"        <button class=\"btn primary\" onclick=\"setInterface('rs232')\">RS232</button>"
"      </div>"
"      <div style=\"margin-top:10px;\">"
"        <label>Скорость:</label>"
"        <select id=\"baudRate\">"
"          <option value=\"9600\">9600</option>"
"          <option value=\"19200\">19200</option>"
"          <option value=\"38400\">38400</option>"
"          <option value=\"57600\">57600</option>"
"          <option value=\"115200\" selected>115200</option>"
"        </select>"
"        <div style=\"margin-top:8px;\">"
"          <label>Data bits:</label>"
"          <select id=\"dataBits\">"
"            <option value=\"8\" selected>8</option>"
"            <option value=\"7\">7</option>"
"          </select>"
"          <label style=\"margin-left:12px;\">Parity:</label>"
"          <select id=\"parity\">"
"            <option value=\"none\" selected>None</option>"
"            <option value=\"even\">Even</option>"
"            <option value=\"odd\">Odd</option>"
"          </select>"
"          <label style=\"margin-left:12px;\">Stop:</label>"
"          <select id=\"stopBits\">"
"            <option value=\"1\" selected>1</option>"
"            <option value=\"2\">2</option>"
"          </select>"
"        </div>"
"        <div style=\"margin-top:8px;\">"
"          <label>RTS/CTS:</label>"
"          <input type=\"checkbox\" id=\"rtscts\"> Enable"
"        </div>"
"        <div style=\"margin-top:8px;\">"
"          <button class=\"btn primary\" onclick=\"applyPortSettings()\">Применить параметры порта</button>"
"        </div>"
"      </div>"
"    </div>"
"    <div id=\"section-wifi\" class=\"card\" style=\"display:none;\">"
"      <h3>Настройки Wi-Fi</h3>"
"      <div>"
"        <label>SSID:</label><input id=\"wifi_ssid\" placeholder=\"Имя сети\" style=\"width:200px\">"
"      </div>"
"      <div>"
"        <label>Пароль:</label><input id=\"wifi_pass\" placeholder=\"Пароль\" type=\"password\" style=\"width:200px\">"
"      </div>"
"      <div style=\"margin-top:10px;\">"
"        <button class=\"btn success\" onclick=\"applyWifi()\">Применить</button>"
"      </div>"
"    </div>"
"    <div id=\"section-status\" class=\"card\">"
"      <h3>Статус</h3>"
"      <div id=\"status\">Загрузка...</div>"
"    </div>"
"    <div id=\"section-monitor\" class=\"card\" style=\"display:none;\">"
"      <h3>Монитор</h3>"
"      <div style=\"margin-bottom:15px;\">"
"        <h4>Отправка данных (HEX формат)</h4>"
"        <div style=\"margin-bottom:8px;\">"
"          <input type=\"text\" id=\"hexInput\" placeholder=\"Введите HEX (пример: 01 03 00 00 00 01 84 0A)\" style=\"width: 400px;\">"
"          <button class=\"btn primary\" onclick=\"sendHex()\">Отправить</button>"
"        </div>"
"        <div style=\"font-size: 12px; color: #666;\">"
"          Введите данные через пробел: 01 02 03 04 или без пробела: 01020304"
"        </div>"
"      </div>"
"      <div style=\"margin-bottom:8px;\">"
"        <button class=\"btn danger\" onclick=\"clearLog()\">Очистить лог</button>"
"      </div>"
"      <div id=\"log\"></div>"
"    </div>"
"  </div>"
"</div>"
"<script>"
"function setActiveNav(id) {"
"  document.querySelectorAll('.nav button').forEach(b=>b.classList.remove('active'));"
"  var btn = document.getElementById('nav-'+id); if(btn) btn.classList.add('active');"
"}"
"function showSection(id) {"
"  setActiveNav(id);"
"  document.getElementById('section-port').style.display = (id==='port') ? 'block' : 'none';"
"  document.getElementById('section-wifi').style.display = (id==='wifi') ? 'block' : 'none';"
"  document.getElementById('section-status').style.display = (id==='status') ? 'block' : 'none';"
"  document.getElementById('section-monitor').style.display = (id==='monitor') ? 'block' : 'none';"
"}"
"function log(msg) {"
"    var logDiv = document.getElementById('log');"
"    if(!logDiv) return;"
"    logDiv.innerHTML += new Date().toLocaleTimeString() + ' ' + msg + '<br>';"
"    logDiv.scrollTop = logDiv.scrollHeight;"
"}"
"function updateStatus() {"
"    fetch('/api/status').then(r => r.json()).then(data => {"
"        var status = document.getElementById('status');"
"        if(status) {"
"            var html = '';"
"            html += 'Интерфейс: ' + data.interface + '<br>';"
"            html += 'TCP клиенты: ' + data.tcp_clients + '<br>';"
"            if(data.clients && data.clients.length) {"
"                html += 'Клиенты: ' + data.clients.map(c=>c.ip+':' + c.port).join(', ') + '<br>';"
"            }"
"            html += 'MQTT: ' + (data.mqtt_connected ? 'Подключен' : 'Отключен') + '<br>';"
"            html += 'WiFi режим: ' + data.wifi_mode + '<br>';"
"            html += 'Heap free: ' + data.free_heap + ' bytes<br>';"
"            if(data.port_settings) {"
"                html += 'Параметры порта: ' + data.port_settings.baud + ',' + data.port_settings.data_bits + data.port_settings.parity + ',' + data.port_settings.stop_bits + ', RTS/CTS=' + (data.port_settings.rtscts ? 'yes' : 'no') + '<br>';"
"            }"
"            status.innerHTML = html;"
"        }"
"    }).catch(err => log('Ошибка статуса: ' + err));"
"}"

"function setSelectValue(sel, val) {"
"  if(!sel) return;"
"  for(var i=0;i<sel.options.length;i++){ if(sel.options[i].value==String(val)){ sel.value=String(val); return; } }"
"  var opt = document.createElement('option'); opt.value = String(val); opt.text = String(val); sel.add(opt); sel.value = String(val);"
"}"

"function loadPortSettings() {"
"  fetch('/api/port').then(r=>r.json()).then(p=>{"
"    try{ setSelectValue(document.getElementById('baudRate'), p.baud); }catch(e){}"
"    try{ setSelectValue(document.getElementById('dataBits'), p.data_bits); }catch(e){}"
"    try{ document.getElementById('parity').value = p.parity; }catch(e){}"
"    try{ document.getElementById('stopBits').value = p.stop_bits; }catch(e){}"
"    try{ document.getElementById('rtscts').checked = !!p.rtscts; }catch(e){}"
"  }).catch(err=>{ console.log('port load error', err); });"
"}"
"function setInterface(mode) {"
"    fetch('/api/interface', { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({mode: mode}) }).then(r => r.text()).then(r => { log('Интерфейс: ' + mode + ' - ' + r); updateStatus(); });"
"}"
"function setBaud() {"
"    var baud = document.getElementById('baudRate').value;"
"    fetch('/api/baud', { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({baud: parseInt(baud)}) }).then(r => r.text()).then(r => { log('Скорость: ' + baud + ' - ' + r); });"
"}"
"function applyPortSettings() {"
"    var baud = parseInt(document.getElementById('baudRate').value);"
"    var dataBits = parseInt(document.getElementById('dataBits').value);"
"    var parity = document.getElementById('parity').value;"
"    var stopBits = parseInt(document.getElementById('stopBits').value);"
"    var rtscts = document.getElementById('rtscts').checked;"
"    var body = { baud: baud, data_bits: dataBits, parity: parity, stop_bits: stopBits, rtscts: rtscts };"
"    fetch('/api/port', { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body) }).then(r => r.text()).then(r => { log('Параметры порта сохранены во временную память. Нажмите \"Сохранить\" для записи в NVS'); });"
"}"
"function sendModbus() {"
"    var addr = parseInt(document.getElementById('modbusAddr').value);"
"    var func = parseInt(document.getElementById('modbusFunc').value);"
"    var start = parseInt(document.getElementById('modbusStart').value);"
"    var qty = parseInt(document.getElementById('modbusQty').value);"
"    fetch('/api/modbus', { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({address: addr, function: func, start_address: start, quantity: qty}) }).then(r => r.text()).then(r => { log('Modbus: ' + r); });"
"}"
"function sendHex() {"
"    var hexInput = document.getElementById('hexInput').value.trim();"
"    if(!hexInput) { log('ОШИБКА: Введите HEX данные'); return; }"
"    fetch('/api/uart_send', { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({data: hexInput}) }).then(r => r.text()).then(r => { log('Отправлено: ' + hexInput); }).catch(err => { log('ОШИБКА отправки: ' + err); });"
"}"
"/* pollUartData removed from main page; monitor page handles its own polling */\n"
"function clearLog() { var el = document.getElementById('log'); if(el) el.innerHTML = ''; fetch('/api/uart_log_clear', { method: 'POST' }).then(r=>r.text()).then(t=>console.log('log clear', t)); }"
"function applyWifi() { var ssid = document.getElementById('wifi_ssid').value; var pass = document.getElementById('wifi_pass').value; fetch('/api/wifi', { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({ssid: ssid, password: pass}) }).then(r => r.text()).then(r => { log('WiFi: ' + r); }); }"
"function saveConfig() { fetch('/api/save', { method: 'POST' }).then(r => r.text()).then(r => { log('Save: ' + r); }); }"
"function rebootDevice() { if(!confirm('Перезагрузить устройство?')) return; fetch('/api/reboot', { method: 'POST' }).then(r => r.text()).then(r => { log('Reboot: ' + r); }); }"
"setInterval(updateStatus, 2000);"
"/* polling disabled on main page; enabled on /monitor page only */\n"
"updateStatus();"
"loadPortSettings();"
"showSection('port');"
"</script>"
"</body>"
"</html>";

// API: Статус
static esp_err_t api_status_handler(httpd_req_t *req)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "interface", rs485_mode ? "RS485" : "RS232");
    cJSON_AddNumberToObject(root, "tcp_clients", tcp_client_count);
    cJSON_AddBoolToObject(root, "mqtt_connected", mqtt_connected);

    // WiFi mode (AP/STA/APSTA)
    wifi_mode_t wmode;
    if (esp_wifi_get_mode(&wmode) == ESP_OK) {
        const char *mstr = "?";
        switch (wmode) {
            case WIFI_MODE_STA: mstr = "STA"; break;
            case WIFI_MODE_AP: mstr = "AP"; break;
            case WIFI_MODE_APSTA: mstr = "APSTA"; break;
            case WIFI_MODE_NULL: mstr = "NONE"; break;
            default: break;
        }
        cJSON_AddStringToObject(root, "wifi_mode", mstr);
    } else {
        cJSON_AddStringToObject(root, "wifi_mode", "error");
    }

    // heap info
    size_t freeh = esp_get_free_heap_size();
    cJSON_AddNumberToObject(root, "free_heap", freeh);

    // port settings
    cJSON *port = cJSON_CreateObject();
    cJSON_AddNumberToObject(port, "baud", g_port_settings.baud);
    cJSON_AddNumberToObject(port, "data_bits", g_port_settings.data_bits);
    cJSON_AddStringToObject(port, "parity", g_port_settings.parity);
    cJSON_AddNumberToObject(port, "stop_bits", g_port_settings.stop_bits);
    cJSON_AddBoolToObject(port, "rtscts", g_port_settings.rtscts);
    cJSON_AddItemToObject(root, "port_settings", port);

    // client detail list
    cJSON *clients = cJSON_CreateArray();
    for (int i = 0; i < TCP_MAX_CLIENTS; i++) {
        int sock = tcp_clients[i];
        if (sock < 0) continue;
        struct sockaddr_in peer;
        socklen_t plen = sizeof(peer);
        if (getpeername(sock, (struct sockaddr*)&peer, &plen) == 0) {
            cJSON *ci = cJSON_CreateObject();
            cJSON_AddStringToObject(ci, "ip", inet_ntoa(peer.sin_addr));
            cJSON_AddNumberToObject(ci, "port", ntohs(peer.sin_port));
            cJSON_AddItemToArray(clients, ci);
        }
    }
    cJSON_AddItemToObject(root, "clients", clients);

    char *json_str = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_str, strlen(json_str));
    
    free((void*)json_str);
    cJSON_Delete(root);
    return ESP_OK;
}

// API: Управление интерфейсом
static esp_err_t api_interface_handler(httpd_req_t *req)
{
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    
    buf[ret] = '\0';
    cJSON *json = cJSON_Parse(buf);
    
    if (json) {
        cJSON *mode = cJSON_GetObjectItem(json, "mode");
        if (mode && cJSON_IsString(mode)) {
            bool rs485 = strcmp(mode->valuestring, "rs485") == 0;
            gpio_set_level(MUX_SEL_PIN, rs485 ? 1 : 0);
            rs485_mode = rs485;
            
            // Сохраняем выбор интерфейса в NVS
            nvs_handle_t nvs_handle;
            if (nvs_open("storage", NVS_READWRITE, &nvs_handle) == ESP_OK) {
                nvs_set_u8(nvs_handle, "interface_mode", rs485 ? 1 : 0);
                nvs_commit(nvs_handle);
                nvs_close(nvs_handle);
                ESP_LOGI(TAG, "Saved interface mode to NVS: %s", rs485 ? "RS485" : "RS232");
            }
            
            httpd_resp_send(req, "OK", 2);
            ESP_LOGI(TAG, "Interface set to: %s", rs485 ? "RS485" : "RS232");
        }
        cJSON_Delete(json);
    }
    
    return ESP_OK;
}

// API: Управление скоростью
static esp_err_t api_baud_handler(httpd_req_t *req)
{
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    
    buf[ret] = '\0';
    cJSON *json = cJSON_Parse(buf);
    
    if (json) {
        cJSON *baud = cJSON_GetObjectItem(json, "baud");
        if (baud && cJSON_IsNumber(baud)) {
            uart_set_baudrate(UART_PORT_NUM, baud->valueint);
            g_port_settings.baud = baud->valueint;
            // Сохраняем скорость в NVS
            nvs_handle_t nvs_handle;
            if (nvs_open("storage", NVS_READWRITE, &nvs_handle) == ESP_OK) {
                nvs_set_u32(nvs_handle, "port_baud", g_port_settings.baud);
                nvs_commit(nvs_handle);
                nvs_close(nvs_handle);
                ESP_LOGI(TAG, "Saved port baud to NVS: %d", g_port_settings.baud);
            } else {
                ESP_LOGW(TAG, "Failed to open NVS to save port baud");
            }
            httpd_resp_send(req, "OK", 2);
            ESP_LOGI(TAG, "Baud rate set to: %d", baud->valueint);
        }
        cJSON_Delete(json);
    }
    
    return ESP_OK;
}

// API: Modbus RTU запрос
static esp_err_t api_modbus_handler(httpd_req_t *req)
{
    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    
    buf[ret] = '\0';
    cJSON *json = cJSON_Parse(buf);
    
    if (json) {
        cJSON *addr = cJSON_GetObjectItem(json, "address");
        cJSON *func = cJSON_GetObjectItem(json, "function");
        cJSON *start = cJSON_GetObjectItem(json, "start_address");
        cJSON *qty = cJSON_GetObjectItem(json, "quantity");
        cJSON *value = cJSON_GetObjectItem(json, "value");
        
        if (addr && func && start && qty) {
            // Формирование Modbus RTU запроса
            uint8_t frame[10];
            frame[0] = addr->valueint;
            frame[1] = func->valueint;
            frame[2] = start->valueint >> 8;
            frame[3] = start->valueint & 0xFF;
            
            int frame_len = 8; // 6 байт данных + 2 байта CRC
            
            // Для функций записи используем значение
            if (func->valueint == 5) {
                // Write Single Coil (5) - FF00 для ON, 0000 для OFF
                if (value && value->valueint != 0) {
                    frame[4] = 0xFF;
                    frame[5] = 0x00;
                } else {
                    frame[4] = 0x00;
                    frame[5] = 0x00;
                }
            } else if (func->valueint == 6) {
                // Write Single Register (6) - любое значение 0-65535
                frame[4] = value ? (value->valueint >> 8) & 0xFF : 0;
                frame[5] = value ? value->valueint & 0xFF : 0;
            } else if (func->valueint == 15) {
                // Write Multiple Coils (15)
                frame[4] = qty->valueint >> 8;
                frame[5] = qty->valueint & 0xFF;
                // Byte count для коилов = (qty + 7) / 8
                int byte_count = (qty->valueint + 7) / 8;
                frame[6] = byte_count;
                // Заполняем данные: если значение != 0, все коилы включены, иначе все отключены
                uint32_t val = value ? value->valueint : 0;
                if (val != 0) {
                    // Все коилы включены
                    int full_bytes = qty->valueint / 8;
                    int remaining_bits = qty->valueint % 8;
                    // Полные байты заполняем 0xFF
                    for (int i = 0; i < full_bytes; i++) {
                        frame[7 + i] = 0xFF;
                    }
                    // Последний неполный байт заполняем нужное количество бит
                    if (remaining_bits > 0) {
                        uint8_t mask = (1 << remaining_bits) - 1;
                        frame[7 + full_bytes] = mask;
                    }
                } else {
                    // Все коилы отключены
                    for (int i = 0; i < byte_count; i++) {
                        frame[7 + i] = 0x00;
                    }
                }
                frame_len = 7 + byte_count + 2; // адрес+функция+начало+кол-во+byte_count+данные+CRC
            } else if (func->valueint == 16) {
                // Write Multiple Registers (16)
                frame[4] = qty->valueint >> 8;
                frame[5] = qty->valueint & 0xFF;
                // Byte count для регистров = qty * 2
                int byte_count = qty->valueint * 2;
                frame[6] = byte_count;
                // Заполняем регистры одинаковым значением
                uint32_t val = value ? value->valueint : 0;
                for (int i = 0; i < qty->valueint; i++) {
                    frame[7 + i * 2] = (val >> 8) & 0xFF;      // старший байт
                    frame[7 + i * 2 + 1] = val & 0xFF;         // младший байт
                }
                frame_len = 7 + byte_count + 2;
            } else {
                // Функции чтения (1, 2, 3, 4)
                frame[4] = qty->valueint >> 8;
                frame[5] = qty->valueint & 0xFF;
            }
            
            // CRC16
            uint16_t crc = 0xFFFF;
            for (int i = 0; i < frame_len - 2; i++) {
                crc ^= frame[i];
                for (int j = 0; j < 8; j++) {
                    if (crc & 0x0001) {
                        crc = (crc >> 1) ^ 0xA001;
                    } else {
                        crc >>= 1;
                    }
                }
            }
            frame[frame_len - 2] = crc & 0xFF;
            frame[frame_len - 1] = crc >> 8;
            
            // Логируем отправку
            uart_log_add("TX", frame, frame_len);
            
            // Отправляем через UART очередь
            uint32_t tx_id = 0;
            if (!uart_send_data(frame, frame_len, pdMS_TO_TICKS(100), &tx_id)) {
                httpd_resp_send(req, "QueueFull", 9);
                ESP_LOGW(TAG, "Modbus RTU queue full, cannot send");
            } else {
                httpd_resp_send(req, "Sent", 4);
                ESP_LOGI(TAG, "Modbus RTU enqueued id=%u: addr=%d, func=%d, len=%d", tx_id, addr->valueint, func->valueint, frame_len);
            }
        }
        cJSON_Delete(json);
    }
    
    return ESP_OK;
}

// API: Отправить данные в UART из HEX строки
static esp_err_t api_uart_send_handler(httpd_req_t *req)
{
    char buf[512];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    
    buf[ret] = '\0';
    cJSON *json = cJSON_Parse(buf);
    
    if (!json) {
        httpd_resp_send(req, "ParseError", 10);
        return ESP_FAIL;
    }
    
    cJSON *data = cJSON_GetObjectItem(json, "data");
    if (!data || !cJSON_IsString(data)) {
        httpd_resp_send(req, "NoData", 6);
        cJSON_Delete(json);
        return ESP_FAIL;
    }
    
    // Парсим HEX строку
    const char *hex_str = data->valuestring;
    uint8_t frame[256];
    int frame_len = 0;
    
    // Удаляем пробелы и парсим HEX
    for (int i = 0; hex_str[i] && frame_len < 256; i++) {
        if (hex_str[i] == ' ' || hex_str[i] == ':') continue;
        
        if (i + 1 < strlen(hex_str)) {
            char hex_byte[3] = {hex_str[i], hex_str[i+1], 0};
            long val = strtol(hex_byte, NULL, 16);
            if (val >= 0 && val <= 255) {
                frame[frame_len++] = (uint8_t)val;
                i++; // Пропускаем второй символ пары
            }
        }
    }
    
    if (frame_len == 0) {
        httpd_resp_send(req, "InvalidHex", 10);
        cJSON_Delete(json);
        return ESP_FAIL;
    }
    
    // Отправляем в UART
    uint32_t tx_id = 0;
    if (!uart_send_data(frame, frame_len, pdMS_TO_TICKS(100), &tx_id)) {
        httpd_resp_send(req, "QueueFull", 9);
        ESP_LOGW(TAG, "UART queue full, cannot send %d bytes", frame_len);
    } else {
        // Логируем отправку
        uart_log_add("TX", frame, frame_len);
        
        char log_buf[256];
        int pos = 0;
        for (int i = 0; i < frame_len && i < 50; i++) {
            pos += snprintf(log_buf + pos, sizeof(log_buf) - pos, "%02X ", frame[i]);
        }
        if (frame_len > 50) pos += snprintf(log_buf + pos, sizeof(log_buf) - pos, "... (%d total)", frame_len);
        ESP_LOGI(TAG, "UART sent id=%u: %s", tx_id, log_buf);
        
        // Небольшая задержка чтобы позволить ответу прийти
        // Отправляем OK сразу, монитор будет сам получать данные через polling
        httpd_resp_send(req, "OK", 2);
    }
    
    cJSON_Delete(json);
    return ESP_OK;
}

// API: Применить параметры порта (только обновляет временную память, не применяет к UART)
static esp_err_t api_port_handler(httpd_req_t *req)
{
    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    buf[ret] = '\0';

    cJSON *json = cJSON_Parse(buf);
    if (!json) return ESP_FAIL;

    cJSON *baud = cJSON_GetObjectItem(json, "baud");
    cJSON *data_bits = cJSON_GetObjectItem(json, "data_bits");
    cJSON *parity = cJSON_GetObjectItem(json, "parity");
    cJSON *stop_bits = cJSON_GetObjectItem(json, "stop_bits");
    cJSON *rtscts = cJSON_GetObjectItem(json, "rtscts");

    // Обновляем только временную память (g_port_settings), не применяем к UART
    if (baud && cJSON_IsNumber(baud)) g_port_settings.baud = baud->valueint;
    if (data_bits && cJSON_IsNumber(data_bits)) g_port_settings.data_bits = (data_bits->valueint == 7) ? 7 : 8;
    if (parity && cJSON_IsString(parity)) {
        strncpy(g_port_settings.parity, parity->valuestring, sizeof(g_port_settings.parity) - 1);
        g_port_settings.parity[sizeof(g_port_settings.parity) - 1] = '\0';
    }
    if (stop_bits && cJSON_IsNumber(stop_bits)) g_port_settings.stop_bits = (stop_bits->valueint == 2) ? 2 : 1;
    if (rtscts && cJSON_IsBool(rtscts)) g_port_settings.rtscts = cJSON_IsTrue(rtscts);

    httpd_resp_send(req, "OK", 2);
    ESP_LOGI(TAG, "Port settings updated in memory (not applied to UART): baud=%u data=%d parity=%s stop=%d rtscts=%d", 
             g_port_settings.baud, g_port_settings.data_bits, g_port_settings.parity, 
             g_port_settings.stop_bits, g_port_settings.rtscts);

    cJSON_Delete(json);
    return ESP_OK;
}

// API: Получить текущие параметры порта
static esp_err_t api_port_get_handler(httpd_req_t *req)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "baud", g_port_settings.baud);
    cJSON_AddNumberToObject(root, "data_bits", g_port_settings.data_bits);
    cJSON_AddStringToObject(root, "parity", g_port_settings.parity);
    cJSON_AddNumberToObject(root, "stop_bits", g_port_settings.stop_bits);
    cJSON_AddBoolToObject(root, "rtscts", g_port_settings.rtscts);

    char *json_str = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_str, strlen(json_str));

    free((void*)json_str);
    cJSON_Delete(root);
    return ESP_OK;
}

// API: Получить данные из UART (для монитора)
static esp_err_t api_uart_read_handler(httpd_req_t *req)
{
    uint8_t buffer[256];
    size_t len = uart_read_data(buffer, sizeof(buffer));
    if (len == 0) {
        httpd_resp_send(req, "{\"data\":\"\"}", 12);
        return ESP_OK;
    }
    
    // Добавляем в лог
    uart_log_add("RX", buffer, len);
    
    // Конвертируем в HEX JSON
    cJSON *root = cJSON_CreateObject();
    char hex_str[512] = {0};
    int pos = 0;
    
    for (size_t i = 0; i < len && i < 128; i++) {
        pos += snprintf(hex_str + pos, sizeof(hex_str) - pos, "%02X ", buffer[i]);
    }
    if (len > 128) {
        pos += snprintf(hex_str + pos, sizeof(hex_str) - pos, "... (%zu total)", len);
    }
    
    cJSON_AddStringToObject(root, "data", hex_str);
    cJSON_AddNumberToObject(root, "length", len);
    
    char *json_str = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_str, strlen(json_str));
    
    free((void*)json_str);
    cJSON_Delete(root);
    ESP_LOGI(TAG, "UART Read: %zu bytes", len);
    return ESP_OK;
}

// API: Получить лог UART (все TX и RX)
static esp_err_t api_uart_log_handler(httpd_req_t *req)
{
    cJSON *root = cJSON_CreateArray();
    
    portENTER_CRITICAL(&g_uart_log.lock);
    
    // Отправляем записи в правильном порядке
    for (int i = 0; i < g_uart_log.count; i++) {
        int idx = (g_uart_log.last_index - g_uart_log.count + i + UART_LOG_MAX_ENTRIES) % UART_LOG_MAX_ENTRIES;
        uart_log_entry_t *entry = &g_uart_log.entries[idx];
        
        cJSON *item = cJSON_CreateObject();
        cJSON_AddStringToObject(item, "time", entry->timestamp);
        cJSON_AddStringToObject(item, "dir", entry->direction);
        cJSON_AddStringToObject(item, "data", entry->hex_data);
        cJSON_AddNumberToObject(item, "len", entry->data_len);
        
        cJSON_AddItemToArray(root, item);
    }
    
    portEXIT_CRITICAL(&g_uart_log.lock);
    
    char *json_str = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_str, strlen(json_str));
    
    free((void*)json_str);
    cJSON_Delete(root);
    return ESP_OK;
}

// API: Очистить лог UART
static esp_err_t api_uart_log_clear_handler(httpd_req_t *req)
{
    portENTER_CRITICAL(&g_uart_log.lock);
    g_uart_log.count = 0;
    g_uart_log.last_index = 0;
    portEXIT_CRITICAL(&g_uart_log.lock);
    
    httpd_resp_send(req, "OK", 2);
    ESP_LOGI(TAG, "UART log cleared");
    return ESP_OK;
}

// API: Применить WiFi (ssid/password) и сохранить в NVS
static esp_err_t api_wifi_handler(httpd_req_t *req)
{
    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    buf[ret] = '\0';

    cJSON *json = cJSON_Parse(buf);
    if (!json) return ESP_FAIL;

    cJSON *ssid = cJSON_GetObjectItem(json, "ssid");
    cJSON *pass = cJSON_GetObjectItem(json, "password");

    if (ssid && cJSON_IsString(ssid) && pass && cJSON_IsString(pass)) {
        wifi_config_t wifi_config = {0};
        strncpy((char*)wifi_config.sta.ssid, ssid->valuestring, sizeof(wifi_config.sta.ssid)-1);
        strncpy((char*)wifi_config.sta.password, pass->valuestring, sizeof(wifi_config.sta.password)-1);
        wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

        // Если устройство было запущено только в режиме AP, STA-интерфейс
        // не доступен и esp_wifi_set_config вернёт ошибку. Переключаем
        // режим Wi-Fi на AP+STA, чтобы разрешить настройку клиента.
        wifi_mode_t cur_mode;
        if (esp_wifi_get_mode(&cur_mode) == ESP_OK && cur_mode == WIFI_MODE_AP) {
            ESP_LOGI(TAG, "Switching WiFi mode AP->APSTA to accept STA config");
            esp_err_t merr = esp_wifi_set_mode(WIFI_MODE_APSTA);
            if (merr != ESP_OK) {
                ESP_LOGW(TAG, "Failed to change WiFi mode: %s", esp_err_to_name(merr));
            }
            // если WiFi уже был запущен, достаточно установить режим;
            // драйвер продолжит работу без перезапуска
        }

        esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
        if (err != ESP_OK) {
            httpd_resp_send(req, "SetConfigErr", strlen("SetConfigErr"));
            ESP_LOGW(TAG, "esp_wifi_set_config STA returned %s", esp_err_to_name(err));
            cJSON_Delete(json);
            // возвращаем ESP_OK, чтобы httpd не выводил ошибку, но
            // клиенту уже отправлен статус строки
            return ESP_OK;
        }

        esp_wifi_connect();

        // Сохраняем в NVS
        nvs_handle_t nvs_handle;
        if (nvs_open("storage", NVS_READWRITE, &nvs_handle) == ESP_OK) {
            nvs_set_str(nvs_handle, "wifi_ssid", ssid->valuestring);
            nvs_set_str(nvs_handle, "wifi_pass", pass->valuestring);
            nvs_commit(nvs_handle);
            nvs_close(nvs_handle);
        }

        httpd_resp_send(req, "OK", 2);
        ESP_LOGI(TAG, "WiFi apply requested: SSID=%s", ssid->valuestring);
    } else {
        httpd_resp_send(req, "BadRequest", 10);
    }

    cJSON_Delete(json);
    return ESP_OK;
}

// API: Сохранить текущую конфигурацию WiFi в NVS
static esp_err_t api_save_handler(httpd_req_t *req)
{
    // Получаем текущую WiFi конфигурацию
    wifi_config_t wifi_config;
    if (esp_wifi_get_config(WIFI_IF_STA, &wifi_config) != ESP_OK) {
        httpd_resp_send(req, "GetConfigErr", strlen("GetConfigErr"));
        return ESP_FAIL;
    }

    // Открываем NVS и сохраняем WiFi + параметры порта
    nvs_handle_t nvs_handle;
    if (nvs_open("storage", NVS_READWRITE, &nvs_handle) == ESP_OK) {
        // Сохраняем WiFi
        nvs_set_str(nvs_handle, "wifi_ssid", (const char*)wifi_config.sta.ssid);
        nvs_set_str(nvs_handle, "wifi_pass", (const char*)wifi_config.sta.password);
        
        // Сохраняем параметры порта из g_port_settings
        nvs_set_u32(nvs_handle, "port_baud", g_port_settings.baud);
        nvs_set_i32(nvs_handle, "port_data_bits", g_port_settings.data_bits);
        nvs_set_str(nvs_handle, "port_parity", g_port_settings.parity);
        nvs_set_i32(nvs_handle, "port_stop_bits", g_port_settings.stop_bits);
        nvs_set_u8(nvs_handle, "port_rtscts", g_port_settings.rtscts ? 1 : 0);
        
        nvs_commit(nvs_handle);
        nvs_close(nvs_handle);
        httpd_resp_send(req, "OK", 2);
        ESP_LOGI(TAG, "Config saved to NVS: WiFi SSID=%s; Port baud=%u data=%d parity=%s stop=%d rtscts=%d", 
                 wifi_config.sta.ssid, g_port_settings.baud, g_port_settings.data_bits, 
                 g_port_settings.parity, g_port_settings.stop_bits, g_port_settings.rtscts);
        return ESP_OK;
    }

    httpd_resp_send(req, "NVSErr", 5);
    return ESP_FAIL;
}

// API: Перезагрузка устройства
static esp_err_t api_reboot_handler(httpd_req_t *req)
{
    httpd_resp_send(req, "Rebooting", strlen("Rebooting"));
    // Небольшая задержка чтобы ответ успел уйти
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
    return ESP_OK;
}

// HTML страница
static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, html_page, strlen(html_page));
    return ESP_OK;
}

// Страница монитора (отдельная страница)
static const char monitor_page[] =
"<!DOCTYPE html>"
"<html><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>Монитор UART</title>"
"<style>:root{--primary:#3498db;--success:#2ecc71;--danger:#e74c3c;--bg:#f0f0f0;--card-bg:#fff;--text:#333;}*{box-sizing:border-box;}body{font-family:Arial,Helvetica,sans-serif;margin:10px;background:var(--bg);color:var(--text);} .card{background:var(--card-bg);padding:15px;border-radius:8px;margin:8px 0;box-shadow:0 1px 3px rgba(0,0,0,.08);} .row{margin-bottom:6px;}#log{background:#000;color:#0f0;padding:10px;height:50vh;overflow:auto;font-family:monospace;}button,input,select{padding:8px;border-radius:4px;border:1px solid #ccc;transition:background-color .2s,transform .1s;}button{cursor:pointer;}button:hover{transform:translateY(-1px);}button:active{transform:scale(.98);} .device-item{background:#fff;padding:6px;margin:4px 0;border-left:3px solid var(--primary);}#scanProgressBar{transition:width .3s;}</style>"
"</head><body>"
"<h2>Монитор UART</h2>"
"<div class=\"row\">"
"  <input id=\"hexInput\" placeholder=\"HEX (01 02 03)\" style=\"width:260px\">"
"  <button class=\"btn primary\" onclick=\"sendHex()\">Отправить</button>"
"  <button class=\"btn danger\" onclick=\"clearLog()\">Очистить</button>"
"  <button class=\"btn\" onclick=\"location.href='/'\">Назад</button>"
"</div>"
"<div class=\"card\">"
"  <strong>Modbus RTU Запрос</strong><br>"
"  Адрес: <input id=\"modbusAddr\" value=\"1\" style=\"width:50px\"> Функция: <select id=\"modbusFunc\" style=\"width:160px\" onchange=\"updateModbusUI()\">"
"    <option value=\"1\">1 Read Coils</option>"
"    <option value=\"2\">2 Read Discrete Inputs</option>"
"    <option value=\"3\" selected>3 Read Holding Registers</option>"
"    <option value=\"4\">4 Read Input Registers</option>"
"    <option value=\"5\">5 Write Single Coil</option>"
"    <option value=\"6\">6 Write Single Register</option>"
"    <option value=\"15\">15 Write Multiple Coils</option>"
"    <option value=\"16\">16 Write Multiple Registers</option>"
"  </select> Старт: <input id=\"modbusStart\" value=\"0\" style=\"width:70px\"> Кол-во: <input id=\"modbusQty\" value=\"1\" style=\"width:50px\"> <span id=\"valueLabel\" style=\"display:none;margin-left:8px;\">Значение: </span><input id=\"modbusValue\" value=\"0\" style=\"width:70px;display:none\" /> <button class=\"btn primary\" onclick=\"sendModbus()\">Send</button>"
"</div>"
"<div class=\"card\">"
"  <strong>Сканирование Modbus</strong><br>"
"  Диапазон адресов: <input id=\"scanStart\" value=\"1\" style=\"width:50px\"> - <input id=\"scanEnd\" value=\"247\" style=\"width:50px\"> | "
"  Функция: <select id=\"scanFunc\" style=\"width:100px\"><option value=\"3\">Func 3</option><option value=\"4\">Func 4</option></select> | "
"  Таймаут: <input id=\"scanTimeout\" value=\"500\" style=\"width:60px\"> мс | "
"  <button id=\"scanBtn\" class=\"btn primary\" onclick=\"startScan()\">Начать сканирование</button><br>"
"  <div id=\"scanProgress\" style=\"display:none;margin-top:8px;\">"
"    <div style=\"background:#e0e0e0;border-radius:4px;height:20px;width:400px;overflow:hidden;\">"
"      <div id=\"scanProgressBar\" style=\"background:#4caf50;height:100%;width:0%;transition:width 0.3s\"></div>"
"    </div>"
"    <div id=\"scanProgressText\" style=\"font-size:12px;margin-top:4px\">0%</div>"
"  </div>"
"  <div id=\"scanResults\"><strong>Найдено устройств:</strong><div id=\"scanResultsList\"></div></div>"
"</div>"
"<div id=\"log\">Загрузка...</div>"
"<script>"
"var pollId=0;"
"var scanInProgress=false;var scanStatusInterval=null;"
"var lastLogCount=0;"
"function appendLog(txt){var d=document.getElementById(\"log\"); if(!d) return; d.innerHTML+=new Date().toLocaleTimeString()+ ' ' + txt + '<br>'; d.scrollTop=d.scrollHeight;}"
"function updateModbusUI(){var f=parseInt(document.getElementById(\"modbusFunc\").value); var vl=document.getElementById(\"valueLabel\"); var vi=document.getElementById(\"modbusValue\"); if([5,6,15,16].includes(f)){vl.style.display='inline-block'; vi.style.display='inline-block';}else{vl.style.display='none'; vi.style.display='none';}}"
"function sendHex(){var v=document.getElementById(\"hexInput\").value.trim();if(!v){appendLog('Ошибка: пустой HEX');return;}fetch('/api/uart_send',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({data:v})}).then(r=>r.text()).then(t=>appendLog('UART send -> '+t)).catch(e=>appendLog('UART send err'));}"
"function sendModbus(){var a=parseInt(document.getElementById(\"modbusAddr\").value)||0;var f=parseInt(document.getElementById(\"modbusFunc\").value)||0;var s=parseInt(document.getElementById(\"modbusStart\").value)||0;var q=parseInt(document.getElementById(\"modbusQty\").value)||0; if(a<=0){appendLog('Modbus: неверный адрес');return;} var body={address:a, function:f, start_address:s, quantity:q}; if([5,6,15,16].includes(f)){var v=parseInt(document.getElementById(\"modbusValue\").value)||0; body.value=v;} fetch('/api/modbus',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}).then(r=>r.text()).then(t=>appendLog('Modbus -> '+t)).catch(e=>appendLog('Modbus send err'));}"
"function clearLog(){lastLogCount=0; fetch('/api/uart_log_clear',{method:'POST'}).then(()=>document.getElementById(\"log\").innerHTML='');}"
"function updateLog(){fetch('/api/uart_log').then(r=>r.json()).then(data=>{var d=document.getElementById(\"log\"); if(!d) return; if(Array.isArray(data)){var newCount=data.length; if(lastLogCount<newCount){for(var i=lastLogCount;i<newCount;i++){var e=data[i]; d.innerHTML+=e.time+' ['+e.dir+'] ('+e.len+'b) '+e.data+'<br>';} lastLogCount=newCount;} d.scrollTop=d.scrollHeight;}}).catch(e=>{})};"
"function startScan(){"
"if(scanInProgress){appendLog('Сканирование уже в процессе');return;}"
"var start=parseInt(document.getElementById(\"scanStart\").value)||1;var end=parseInt(document.getElementById(\"scanEnd\").value)||247;var func=parseInt(document.getElementById(\"scanFunc\").value)||3;var timeout=parseInt(document.getElementById(\"scanTimeout\").value)||500;"
"if(start<1||start>247||end<1||end>247||start>end){appendLog('Ошибка: некорректный диапазон адресов');return;}"
"appendLog('Начинаю сканирование устройств...');scanInProgress=true;document.getElementById(\"scanBtn\").disabled=true;document.getElementById(\"scanProgress\").style.display='block';document.getElementById(\"scanProgressBar\").style.width='0%';document.getElementById(\"scanProgressText\").innerText='0%';document.getElementById(\"scanResults\").style.display='none';document.getElementById(\"scanResultsList\").innerHTML='';"
"fetch('/api/port').then(r=>r.json()).then(port=>{var body={start_address:start,end_address:end,function:func,timeout:timeout,retries:2}; if(port){body.baud=port.baud||9600; body.data_bits=port.data_bits||8; body.parity=port.parity||'none'; body.stop_bits=port.stop_bits||1;} return fetch('/api/modbus_scan_start',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});} ).then(r=>r.json()).then(data=>{appendLog('Сканирование запущено'); if(scanStatusInterval) clearInterval(scanStatusInterval); scanStatusInterval = setInterval(function(){ fetch('/api/modbus_scan_status').then(r=>r.json()).then(s=>{ if(!s) return; var p = s.progress||0; document.getElementById(\"scanProgressBar\").style.width = p+'%'; document.getElementById(\"scanProgressText\").innerText = p+'%'; if(Array.isArray(s.devices) && s.devices.length>0){ document.getElementById(\"scanResultsList\").innerHTML = s.devices.map(function(d){return '<div class=\\\"device-item\\\"><strong>Адрес:</strong> '+d.address+' | <strong>Функция:</strong> '+d.function+' | <strong>Время ответа:</strong> '+d.response_time_ms+' мс</div>';}).join(''); document.getElementById(\"scanResults\").style.display='block'; } if(!s.scanning){ appendLog('Сканирование завершено. Найдено '+(s.found||0)+' устройств'); clearInterval(scanStatusInterval); scanStatusInterval=null; scanInProgress=false; document.getElementById(\"scanBtn\").disabled=false; document.getElementById(\"scanProgress\").style.display='none'; } }).catch(e=>{appendLog('Ошибка статуса сканирования: '+e); }); },500); }).catch(e=>{appendLog('Ошибка запуска сканирования: '+e);scanInProgress=false;document.getElementById(\"scanBtn\").disabled=false;document.getElementById(\"scanProgress\").style.display='none';});}"
"function enableMonitor(){fetch('/api/monitor_enable',{method:'POST'}).then(()=>{updateLog(); pollId=setInterval(updateLog,500); updateModbusUI();});}"
"function disableMonitor(){if(pollId) clearInterval(pollId); fetch('/api/monitor_disable',{method:'POST'}); }"
"window.addEventListener('load',enableMonitor); window.addEventListener('beforeunload',disableMonitor);"
"</script></body></html>";

// API: включить/выключить монитор (сбор логов)
static esp_err_t api_monitor_enable_handler(httpd_req_t *req)
{
    portENTER_CRITICAL(&g_uart_log.lock);
    g_uart_log.count = 0;
    g_uart_log.last_index = 0;
    g_monitor_active = true;
    portEXIT_CRITICAL(&g_uart_log.lock);

    httpd_resp_send(req, "OK", 2);
    ESP_LOGI(TAG, "Monitor enabled");
    return ESP_OK;
}

static esp_err_t api_monitor_disable_handler(httpd_req_t *req)
{
    portENTER_CRITICAL(&g_uart_log.lock);
    g_monitor_active = false;
    portEXIT_CRITICAL(&g_uart_log.lock);

    httpd_resp_send(req, "OK", 2);
    ESP_LOGI(TAG, "Monitor disabled");
    return ESP_OK;
}

// Обработчик страницы /monitor
static esp_err_t monitor_root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, monitor_page, strlen(monitor_page));
    return ESP_OK;
}

// API: Запустить сканирование Modbus
// POST body: {baud: 9600, data_bits: 8, parity: "none", stop_bits: 1, 
//             start_address: 1, end_address: 247, function: 3, timeout: 500}
static esp_err_t api_modbus_scan_start_handler(httpd_req_t *req)
{
    char buf[512];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send(req, "BadRequest", 10);
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    // Парсим JSON конфигурацию
    cJSON *json = cJSON_Parse(buf);
    if (!json) {
        httpd_resp_send(req, "JSONError", 9);
        return ESP_FAIL;
    }

    // Получаем параметры со значениями по умолчанию
    modbus_scanner_config_t config = modbus_scanner_get_default_config();

    // Буфер для паритета: копируем строку из JSON, чтобы не ссылаться на освобождаемый буфер
    char parity_buf[16];
    strncpy(parity_buf, config.parity, sizeof(parity_buf) - 1);
    parity_buf[sizeof(parity_buf) - 1] = '\0';
    config.parity = parity_buf;

    cJSON *item;

    if ((item = cJSON_GetObjectItem(json, "baud")) && cJSON_IsNumber(item)) {
        config.baudrate = (uint32_t)item->valuedouble;
    }
    if ((item = cJSON_GetObjectItem(json, "data_bits")) && cJSON_IsNumber(item)) {
        config.data_bits = (uint8_t)item->valuedouble;
    }
    if ((item = cJSON_GetObjectItem(json, "parity")) && cJSON_IsString(item)) {
        strncpy(parity_buf, item->valuestring, sizeof(parity_buf) - 1);
        parity_buf[sizeof(parity_buf) - 1] = '\0';
        config.parity = parity_buf;
    }
    if ((item = cJSON_GetObjectItem(json, "stop_bits")) && cJSON_IsNumber(item)) {
        config.stop_bits = (uint8_t)item->valuedouble;
    }
    if ((item = cJSON_GetObjectItem(json, "start_address")) && cJSON_IsNumber(item)) {
        config.start_address = (uint8_t)item->valuedouble;
    }
    if ((item = cJSON_GetObjectItem(json, "end_address")) && cJSON_IsNumber(item)) {
        config.end_address = (uint8_t)item->valuedouble;
    }
    if ((item = cJSON_GetObjectItem(json, "function")) && cJSON_IsNumber(item)) {
        config.function_code = (uint8_t)item->valuedouble;
    }
    if ((item = cJSON_GetObjectItem(json, "timeout")) && cJSON_IsNumber(item)) {
        config.timeout_ms = (uint16_t)item->valuedouble;
    }
    if ((item = cJSON_GetObjectItem(json, "retries")) && cJSON_IsNumber(item)) {
        config.retries = (uint8_t)item->valuedouble;
    }

    cJSON_Delete(json);

    // Запускаем сканирование в отдельной задаче, чтобы не блокировать веб-сервер
    // Но для простоты сделаем синхронное сканирование с большим таймаутом задачи
    
    // Запускаем асинхронное сканирование в отдельной задаче
    bool started = modbus_scanner_start(&config);

    cJSON *response = cJSON_CreateObject();
    cJSON_AddBoolToObject(response, "started", started);
    cJSON_AddNumberToObject(response, "baud", config.baudrate);
    cJSON_AddNumberToObject(response, "data_bits", config.data_bits);
    cJSON_AddStringToObject(response, "parity", config.parity);
    cJSON_AddNumberToObject(response, "stop_bits", config.stop_bits);
    cJSON_AddNumberToObject(response, "progress", modbus_scanner_get_progress());

    // Also include any current found devices (from previous scan)
    cJSON *devs_arr = cJSON_CreateArray();
    modbus_device_t *tmp_devs = (modbus_device_t*)malloc(sizeof(modbus_device_t) * 247);
    if (tmp_devs) {
        int tmp_count = modbus_scanner_get_last_results(tmp_devs, 247);
        for (int i = 0; i < tmp_count; i++) {
            cJSON *d = cJSON_CreateObject();
            cJSON_AddNumberToObject(d, "address", tmp_devs[i].address);
            cJSON_AddNumberToObject(d, "function", tmp_devs[i].function_code);
            cJSON_AddNumberToObject(d, "response_time_ms", tmp_devs[i].response_time);
            cJSON_AddItemToArray(devs_arr, d);
        }
        free(tmp_devs);
    }
    cJSON_AddItemToObject(response, "devices", devs_arr);

    char *json_str = cJSON_PrintUnformatted(response);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_str, strlen(json_str));

    free((void*)json_str);
    cJSON_Delete(response);

    return ESP_OK;
}

// API: Получить статус сканирования
static esp_err_t api_modbus_scan_status_handler(httpd_req_t *req)
{
    cJSON *response = cJSON_CreateObject();
    cJSON_AddBoolToObject(response, "scanning", modbus_scanner_is_scanning());
    cJSON_AddNumberToObject(response, "progress", modbus_scanner_get_progress());
    
    // Получаем последние результаты (выделяем во внешней куче, чтобы не резать стек httpd)
    modbus_device_t *devices = (modbus_device_t*)malloc(sizeof(modbus_device_t) * 247);
    int count = 0;
    if (devices) {
        count = modbus_scanner_get_last_results(devices, 247);
    }
    cJSON_AddNumberToObject(response, "found", count);

    cJSON *devices_array = cJSON_CreateArray();
    for (int i = 0; i < count; i++) {
        cJSON *dev = cJSON_CreateObject();
        cJSON_AddNumberToObject(dev, "address", devices[i].address);
        cJSON_AddNumberToObject(dev, "function", devices[i].function_code);
        cJSON_AddNumberToObject(dev, "response_time_ms", devices[i].response_time);
        cJSON_AddItemToArray(devices_array, dev);
    }
    cJSON_AddItemToObject(response, "devices", devices_array);
    if (devices) free(devices);
    
    int prog = modbus_scanner_get_progress();
    ESP_LOGI(TAG, "Status requested: scanning=%d progress=%d found=%d", modbus_scanner_is_scanning(), prog, count);
    if (count > 0) {
        for (int i = 0; i < count; i++) {
            ESP_LOGI(TAG, " - device[%d] addr=%d func=%d resp=%ums", i, devices[i].address, devices[i].function_code, devices[i].response_time);
        }
    }

    char *json_str = cJSON_PrintUnformatted(response);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_str, strlen(json_str));
    
    free((void*)json_str);
    cJSON_Delete(response);
    return ESP_OK;
}

// Инициализация веб-сервера
void web_server_init(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.ctrl_port = 32768;
    config.max_open_sockets = 7;
    config.max_uri_handlers = 30;  // Увеличено для новых обработчиков сканера
    
    // Попытка получить текущую скорость UART и поместить в g_port_settings
    {
        uint32_t cur_baud = 0;
        if (uart_get_baudrate(UART_PORT_NUM, &cur_baud) == ESP_OK) {
            g_port_settings.baud = cur_baud;
        }
    }
    
    // Загрузим сохранённые параметры порта из NVS, чтобы UI отобразил их
    nvs_handle_t nvs_handle;
    if (nvs_open("storage", NVS_READONLY, &nvs_handle) == ESP_OK) {
        uint32_t baud = 0;
        int32_t data_bits = 0;
        char parity_buf[8] = {0};
        int32_t stop_bits = 0;
        uint8_t rtscts = 0;
        size_t parity_len = sizeof(parity_buf);

        if (nvs_get_u32(nvs_handle, "port_baud", &baud) == ESP_OK && baud != 0) g_port_settings.baud = baud;
        if (nvs_get_i32(nvs_handle, "port_data_bits", &data_bits) == ESP_OK) g_port_settings.data_bits = (data_bits == 7) ? 7 : 8;
        if (nvs_get_str(nvs_handle, "port_parity", parity_buf, &parity_len) == ESP_OK) {
            strncpy(g_port_settings.parity, parity_buf, sizeof(g_port_settings.parity) - 1);
            g_port_settings.parity[sizeof(g_port_settings.parity) - 1] = '\0';
        }
        if (nvs_get_i32(nvs_handle, "port_stop_bits", &stop_bits) == ESP_OK) g_port_settings.stop_bits = (stop_bits == 2) ? 2 : 1;
        if (nvs_get_u8(nvs_handle, "port_rtscts", &rtscts) == ESP_OK) g_port_settings.rtscts = (rtscts != 0);

        nvs_close(nvs_handle);
    }
    
    ESP_LOGI(TAG, "Port settings: baud=%u data=%d parity=%s stop=%d rtscts=%d", 
             g_port_settings.baud, g_port_settings.data_bits, g_port_settings.parity, 
             g_port_settings.stop_bits, g_port_settings.rtscts);
    ESP_LOGI(TAG, "Interface: %s", rs485_mode ? "RS485" : "RS232");

    httpd_handle_t server = NULL;
    
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t root_uri = {
            .uri = "/",
            .method = HTTP_GET,
            .handler = root_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &root_uri);
        
        httpd_uri_t api_status_uri = {
            .uri = "/api/status",
            .method = HTTP_GET,
            .handler = api_status_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_status_uri);
        
        httpd_uri_t api_interface_uri = {
            .uri = "/api/interface",
            .method = HTTP_POST,
            .handler = api_interface_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_interface_uri);
        
        httpd_uri_t api_baud_uri = {
            .uri = "/api/baud",
            .method = HTTP_POST,
            .handler = api_baud_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_baud_uri);
        
        httpd_uri_t api_modbus_uri = {
            .uri = "/api/modbus",
            .method = HTTP_POST,
            .handler = api_modbus_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_modbus_uri);

        httpd_uri_t api_uart_send_uri = {
            .uri = "/api/uart_send",
            .method = HTTP_POST,
            .handler = api_uart_send_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_uart_send_uri);

        httpd_uri_t api_port_uri = {
            .uri = "/api/port",
            .method = HTTP_POST,
            .handler = api_port_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_port_uri);

        httpd_uri_t api_port_get_uri = {
            .uri = "/api/port",
            .method = HTTP_GET,
            .handler = api_port_get_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_port_get_uri);
        
        httpd_uri_t api_uart_read_uri = {
            .uri = "/api/uart_read",
            .method = HTTP_GET,
            .handler = api_uart_read_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_uart_read_uri);
        
        httpd_uri_t api_uart_log_uri = {
            .uri = "/api/uart_log",
            .method = HTTP_GET,
            .handler = api_uart_log_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_uart_log_uri);
        
        httpd_uri_t api_uart_log_clear_uri = {
            .uri = "/api/uart_log_clear",
            .method = HTTP_POST,
            .handler = api_uart_log_clear_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_uart_log_clear_uri);
        
        httpd_uri_t api_wifi_uri = {
            .uri = "/api/wifi",
            .method = HTTP_POST,
            .handler = api_wifi_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_wifi_uri);

        httpd_uri_t api_save_uri = {
            .uri = "/api/save",
            .method = HTTP_POST,
            .handler = api_save_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_save_uri);

        httpd_uri_t api_reboot_uri = {
            .uri = "/api/reboot",
            .method = HTTP_POST,
            .handler = api_reboot_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_reboot_uri);

        // Маршрут для отдельной страницы монитора
        httpd_uri_t monitor_uri = {
            .uri = "/monitor",
            .method = HTTP_GET,
            .handler = monitor_root_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &monitor_uri);

        httpd_uri_t api_monitor_enable_uri = {
            .uri = "/api/monitor_enable",
            .method = HTTP_POST,
            .handler = api_monitor_enable_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_monitor_enable_uri);

        httpd_uri_t api_monitor_disable_uri = {
            .uri = "/api/monitor_disable",
            .method = HTTP_POST,
            .handler = api_monitor_disable_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_monitor_disable_uri);

        // API для сканирования Modbus
        httpd_uri_t api_modbus_scan_start_uri = {
            .uri = "/api/modbus_scan_start",
            .method = HTTP_POST,
            .handler = api_modbus_scan_start_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_modbus_scan_start_uri);

        httpd_uri_t api_modbus_scan_status_uri = {
            .uri = "/api/modbus_scan_status",
            .method = HTTP_GET,
            .handler = api_modbus_scan_status_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(server, &api_modbus_scan_status_uri);
        
        ESP_LOGI(TAG, "Web server started on port 80");
    } else {
        ESP_LOGE(TAG, "Failed to start web server");
    }
}