// Контроллер пары 4-pin вентиляторов на ESP32-C3.
//
// Сама ESP ничего не решает про температуру дисков: она только
//   - крутит вентиляторы с заданной скоростью (POST /speed),
//   - отдаёт состояние: обороты, режим, температуру своего чипа (GET /status),
//   - страхует: держит последнюю скорость при потере связи, через
//     FAILSAFE_TIMEOUT_MS переходит на FAILSAFE_DUTY, а при остановке
//     вентилятора включает 100 % до ручного сброса (POST /alarm/reset).
//
// Сборка: Arduino IDE, ядро esp32 3.x, плата "ESP32C3 Dev Module",
// USB CDC On Boot: Enabled (для логов в Serial Monitor через USB).

#include <WiFi.h>
#include <esp_wifi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "secrets.h"   // WIFI_SSID и WIFI_PASSWORD

// ---------- Пины ----------
// Оба вентилятора управляются парой: на оба PWM-пина идёт одинаковая скорость.
// PWM идёт через преобразователь уровней 3,3 -> 5 В (не инвертирует).
const int FAN_COUNT = 2;
const int PWM_PINS[FAN_COUNT]  = {10, 6};
const int TACH_PINS[FAN_COUNT] = {7, 5};    // + внешние 10 кОм на 3V3

// ---------- ШИМ ----------
const uint32_t PWM_FREQ_HZ  = 25000;        // стандарт Intel для 4-pin
const uint8_t  PWM_RES_BITS = 10;           // 0..1023
const uint32_t PWM_MAX      = (1UL << PWM_RES_BITS) - 1;

// ---------- Тахометр ----------
const uint32_t PULSES_PER_REV = 2;          // у большинства вентиляторов 2 импульса на оборот
const uint32_t RPM_WINDOW_MS  = 1000;       // окно подсчёта оборотов
const uint32_t TACH_MIN_US    = 1500;       // фильтр помех: импульсы чаще не считаются (до ~20000 об/мин)

// ---------- Защита ----------
const uint32_t FAILSAFE_TIMEOUT_MS = 5UL * 60 * 1000;  // сколько держать последнюю скорость без команд
const int      FAILSAFE_DUTY       = 70;    // скорость без связи с ПК и сразу после включения, %
const int      ALARM_DUTY          = 100;   // скорость при аварии, %
const uint32_t RPM_ALARM_MIN       = 300;   // ниже этого вентилятор считается остановившимся
const uint32_t ALARM_DELAY_MS      = 10000; // сколько обороты должны быть низкими до аварии

// ---------- Сеть ----------
const char* HOSTNAME = "esp-fan";           // имя в DHCP (esp-fan.lan в OpenWrt) и mDNS (esp-fan.local)
const unsigned long IDLE_TIMEOUT_MS       = 10000;  // через сколько мс простоя уходим в энергосбережение
const unsigned long RECONNECT_INTERVAL_MS = 10000;  // как часто перезапускать подключение к WiFi

WebServer server(80);

// ---------- Состояние ----------
portMUX_TYPE tachMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t tachPulses[FAN_COUNT] = {0};
volatile uint32_t tachLastUs[FAN_COUNT] = {0};

uint32_t rpm[FAN_COUNT]        = {0};
uint32_t lowSinceMs[FAN_COUNT] = {0};       // 0 = обороты в норме

int      commandedDuty = -1;                // последняя скорость от ПК, -1 = команд ещё не было
uint32_t lastCmdMs     = 0;
int      appliedDuty   = -1;                // что сейчас реально на PWM
bool     alarmLatched  = false;
uint8_t  alarmMask     = 0;                 // какие вентиляторы вызвали аварию (бит 0 = вентилятор 1)

// --- Динамическое переключение power-save режима WiFi ---
unsigned long lastActivityTime = 0;
bool psActive = false;                      // true - в режиме NONE (без сна, без задержки)

void setPowerSaveMode(bool wantActive) {
    if (wantActive == psActive) return;     // уже в нужном режиме, не дёргаем лишний раз
    if (wantActive) {
        esp_wifi_set_ps(WIFI_PS_NONE);      // полная мощность, без задержки первого пакета
    } else {
        esp_wifi_set_ps(WIFI_PS_MIN_MODEM); // энергосбережение, меньше нагрев в простое
    }
    psActive = wantActive;
}

// ---------- Вентиляторы ----------

void IRAM_ATTR onTachEdge(void* arg) {
    int i = (int)(intptr_t)arg;
    uint32_t now = micros();
    portENTER_CRITICAL_ISR(&tachMux);
    if (now - tachLastUs[i] >= TACH_MIN_US) {
        tachLastUs[i] = now;
        tachPulses[i] = tachPulses[i] + 1;
    }
    portEXIT_CRITICAL_ISR(&tachMux);
}

bool commandFresh() {
    return commandedDuty >= 0 && millis() - lastCmdMs < FAILSAFE_TIMEOUT_MS;
}

const char* currentMode() {
    if (alarmLatched)      return "alarm";     // авария, 100 % до сброса
    if (commandedDuty < 0) return "boot";      // после включения команд ещё не было
    if (!commandFresh())   return "failsafe";  // ПК молчит дольше таймаута
    return "remote";                           // работаем по командам ПК
}

int targetDuty() {
    if (alarmLatched)    return ALARM_DUTY;
    if (!commandFresh()) return FAILSAFE_DUTY;
    return commandedDuty;
}

void applyDuty() {
    int duty = targetDuty();
    if (duty == appliedDuty) return;
    uint32_t raw = (uint32_t)duty * PWM_MAX / 100;  // 100 % -> 1023, ядро выдаёт полностью открытый ШИМ
    for (int i = 0; i < FAN_COUNT; i++) {
        ledcWrite(PWM_PINS[i], raw);
    }
    Serial.printf("Fan duty: %d%% (mode: %s)\n", duty, currentMode());
    appliedDuty = duty;
}

// Раз в RPM_WINDOW_MS пересчитывает обороты и проверяет остановку вентиляторов.
void updateFans() {
    static uint32_t lastMs = 0;
    uint32_t now = millis();
    uint32_t dt = now - lastMs;
    if (dt < RPM_WINDOW_MS) return;
    lastMs = now;

    for (int i = 0; i < FAN_COUNT; i++) {
        portENTER_CRITICAL(&tachMux);
        uint32_t pulses = tachPulses[i];
        tachPulses[i] = 0;
        portEXIT_CRITICAL(&tachMux);

        rpm[i] = pulses * 60000UL / (PULSES_PER_REV * dt);

        // Обороты контролируются при любой заданной скорости, кроме 0 %
        if (appliedDuty > 0 && rpm[i] < RPM_ALARM_MIN) {
            if (lowSinceMs[i] == 0) {
                lowSinceMs[i] = now ? now : 1;
            } else if (!(alarmMask & (1 << i)) && now - lowSinceMs[i] >= ALARM_DELAY_MS) {
                alarmMask |= (1 << i);
                alarmLatched = true;
                Serial.printf("ALARM: fan %d stopped (%lu rpm)\n", i + 1, (unsigned long)rpm[i]);
            }
        } else {
            lowSinceMs[i] = 0;
        }
    }
}

// ---------- HTTP API ----------

String statusJson() {
    uint32_t now = millis();
    String j;
    j.reserve(400);
    j += "{\"mode\":\"";  j += currentMode();  j += "\"";
    j += ",\"duty\":";     j += appliedDuty;
    j += ",\"commanded\":";
    if (commandedDuty < 0) j += "null"; else j += commandedDuty;
    j += ",\"since_command_s\":";
    if (commandedDuty < 0) j += "null"; else j += (now - lastCmdMs) / 1000;
    j += ",\"failsafe_duty\":";      j += FAILSAFE_DUTY;
    j += ",\"failsafe_timeout_s\":"; j += FAILSAFE_TIMEOUT_MS / 1000;
    j += ",\"rpm\":[";
    for (int i = 0; i < FAN_COUNT; i++) {
        if (i) j += ",";
        j += rpm[i];
    }
    j += "],\"alarm\":";   j += alarmLatched ? "true" : "false";
    j += ",\"alarm_fans\":[";
    bool first = true;
    for (int i = 0; i < FAN_COUNT; i++) {
        if (alarmMask & (1 << i)) {
            if (!first) j += ",";
            j += i + 1;
            first = false;
        }
    }
    j += "],\"chip_temp_c\":";
    float chipTemp = temperatureRead();
    if (isnan(chipTemp)) j += "null"; else j += String(chipTemp, 1);
    j += ",\"uptime_s\":"; j += now / 1000;
    j += ",\"rssi\":";     j += (int)WiFi.RSSI();   // int8_t без приведения допишется как символ
    j += ",\"ip\":\"";     j += WiFi.localIP().toString();
    j += "\"}";
    return j;
}

void markActivity() {
    setPowerSaveMode(true);
    lastActivityTime = millis();
}

void sendError(int code, const char* message) {
    String body = "{\"error\":\"";
    body += message;
    body += "\"}";
    server.send(code, "application/json", body);
}

// Целое 0..100 без знаков и пробелов
bool parsePercent(const String& s, int& out) {
    if (s.length() == 0 || s.length() > 3) return false;
    for (unsigned int k = 0; k < s.length(); k++) {
        if (s[k] < '0' || s[k] > '9') return false;
    }
    int v = s.toInt();
    if (v > 100) return false;
    out = v;
    return true;
}

void handleRoot() {
    markActivity();
    server.send(200, "text/plain; charset=utf-8",
        "ESP32-C3 fan controller\n"
        "\n"
        "GET  /status          state as JSON\n"
        "POST /speed duty=N    set both fans to N % (0..100)\n"
        "POST /alarm/reset     clear fan-stop alarm\n");
}

void handleStatus() {
    markActivity();
    server.send(200, "application/json", statusJson());
}

void handleSpeed() {
    markActivity();
    int duty;
    if (!parsePercent(server.arg("duty"), duty)) {
        sendError(400, "duty must be an integer 0..100");
        return;
    }
    commandedDuty = duty;
    lastCmdMs = millis();
    applyDuty();          // при аварии останется 100 %, команда запомнится на потом
    server.send(200, "application/json", statusJson());
}

void handleAlarmReset() {
    markActivity();
    if (alarmLatched) Serial.println("Alarm reset by request");
    alarmLatched = false;
    alarmMask = 0;
    for (int i = 0; i < FAN_COUNT; i++) lowSinceMs[i] = 0;  // если вентилятор всё ещё стоит, авария вернётся через ALARM_DELAY_MS
    applyDuty();
    server.send(200, "application/json", statusJson());
}

void handleNotFound() {
    markActivity();
    sendError(404, "not found, see GET /");
}

// ---------- WiFi ----------

void handleWiFi() {
    static bool wasConnected = false;
    static bool mdnsStarted = false;
    static unsigned long lastAttempt = 0;

    bool connected = WiFi.status() == WL_CONNECTED;

    if (connected && !wasConnected) {
        Serial.print("Connected! IP address: ");
        Serial.println(WiFi.localIP());
        if (!mdnsStarted && MDNS.begin(HOSTNAME)) {
            MDNS.addService("http", "tcp", 80);
            mdnsStarted = true;
        }
        markActivity();   // чтобы не уйти в сон сразу же после подключения
    } else if (!connected && wasConnected) {
        Serial.println("WiFi lost, reconnecting...");
        lastAttempt = millis();
    }
    wasConnected = connected;

    // Вентиляторы от WiFi не зависят: при потере сети ESP просто ждёт и переподключается
    if (!connected && millis() - lastAttempt > RECONNECT_INTERVAL_MS) {
        Serial.println("WiFi: retrying connection...");
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        lastAttempt = millis();
    }
}

// ---------- setup / loop ----------

void setup() {
    // Вентиляторы - первым делом: до первой команды ПК крутим на FAILSAFE_DUTY
    for (int i = 0; i < FAN_COUNT; i++) {
        ledcAttach(PWM_PINS[i], PWM_FREQ_HZ, PWM_RES_BITS);
        pinMode(TACH_PINS[i], INPUT_PULLUP);
        attachInterruptArg(TACH_PINS[i], onTachEdge, (void*)(intptr_t)i, FALLING);
    }
    applyDuty();

    Serial.begin(115200);
    delay(1500);                            // время открыть Serial Monitor до первых логов
    Serial.printf("Fan duty: %d%% until the first command\n", appliedDuty);

    WiFi.setHostname(HOSTNAME);
    WiFi.mode(WIFI_STA);
    esp_wifi_set_ps(WIFI_PS_NONE);          // стартуем в активном режиме - мгновенный отклик сразу после подключения
    psActive = true;
    WiFi.setTxPower(WIFI_POWER_13dBm);      // критично для стабильного коннекта на этой плате

    Serial.print("Connecting to WiFi: ");
    Serial.println(WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);   // не ждём здесь: подключение отслеживает handleWiFi()

    server.on("/", HTTP_GET, handleRoot);
    server.on("/status", HTTP_GET, handleStatus);
    server.on("/speed", HTTP_POST, handleSpeed);
    server.on("/alarm/reset", HTTP_POST, handleAlarmReset);
    server.onNotFound(handleNotFound);
    server.begin();
    lastActivityTime = millis();
}

void loop() {
    updateFans();
    applyDuty();          // переход в failsafe по таймауту и в аварию происходит здесь
    handleWiFi();
    server.handleClient();

    // Простой дольше IDLE_TIMEOUT_MS -> энергосбережение WiFi
    if (psActive && millis() - lastActivityTime > IDLE_TIMEOUT_MS) {
        setPowerSaveMode(false);
    }

    delay(2);             // отдаём время системе, меньше нагрев
}
