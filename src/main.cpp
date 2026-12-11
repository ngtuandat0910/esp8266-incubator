#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <ArduinoOTA.h>
#include <LittleFS.h>
#include <ESPAsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <DHT.h>
#include <PubSubClient.h>
#include <WiFiClientSecureBearSSL.h>
#include <EEPROM.h>
#include <time.h>

#include "config.h"

// EEPROM Backup cho thông tin mạng & MQTT (không bị mất khi nạp lại LittleFS)
#define EEPROM_MAGIC 0x494E4332UL
struct NetBackup {
  uint32_t magic;
  char wifiSsid[33];
  char wifiPass[65];
  bool mqttEnabled;
  char mqttHost[65];
  uint16_t mqttPort;
  char mqttUser[33];
  char mqttPass[65];
  char mqttPrefix[33];
};

// ============================================================
// GLOBAL OBJECTS & STATE
// ============================================================
DHT dht(PIN_DHT, DHT_TYPE);
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

WiFiClient mqttPlainClient;
BearSSL::WiFiClientSecure mqttTlsClient;
PubSubClient mqttClient;

bool ntpSynced = false;
unsigned long lastMqttAttemptMs = 0;
unsigned long lastMqttPubMs = 0;
unsigned long lastWifiCheckMs = 0;
bool wifiScanPending = false;
bool wasWifiConnected = false;

IncubatorConfig cfg;

// Sensor state
float currentTemp = NAN;
float currentHum = NAN;
bool sensorOk = false;
unsigned long lastSensorReadMs = 0;
unsigned long lastValidSensorMs = 0;

// Control mode & outputs
bool autoMode = true;
float ssrPowerPct = 0.0f; // 0..100%
bool ssrState = false;
bool relayHumid = false;
bool relayTurnFwd = false;
bool relayTurnRev = false;
bool relayExhaust = false;

// PID state
float pidIntegral = 0.0f;
float pidLastInput = 0.0f;
bool pidInitialized = false;
unsigned long pidWindowStartMs = 0;

// PID Auto-Tune state (Relay Feedback Method - Tyreus-Luyben)
#define AT_TARGET_CYCLES 3
#define AT_TIMEOUT_MS    1800000UL // 30 phút tối đa
bool autoTuneActive = false;
float atSetpoint = 37.6f;
float atHysteresis = 0.2f;
bool atHeating = true;
uint8_t atCycleCount = 0;
float atPeakHigh = -999.0f;
float atPeakLow = 999.0f;
float atSumAmplitude = 0.0f;
unsigned long atSumPeriodMs = 0;
unsigned long atLastCycleMs = 0;
unsigned long atStartMs = 0;
char atStatusMsg[64] = "Sẵn sàng";

// Egg turning state machine
enum TurnPhase { TURN_IDLE, TURN_RUNNING };
TurnPhase turnPhase = TURN_IDLE;
bool nextTurnIsFwd = true;
unsigned long lastTurnCompletedMs = 0;
unsigned long turnStartMs = 0;

// Timers
unsigned long lastSecTickMs = 0;
unsigned long lastBroadcastMs = 0;
unsigned long lastConfigSaveMs = 0;
bool pendingSaveConfig = false;

// ============================================================
// HARDWARE OUTPUT HELPERS (WITH SAFETY INTERLOCKS)
// ============================================================
void applyOutputs() {
  // Khóa chéo an toàn: không bao giờ bật cả 2 chiều đảo trứng cùng lúc
  if (relayTurnFwd && relayTurnRev) {
    relayTurnFwd = false;
    relayTurnRev = false;
  }

  digitalWrite(PIN_SSR, ssrState ? HIGH : LOW);
  digitalWrite(PIN_RELAY_HUMID, relayHumid ? RELAY_ACTIVE_STATE : RELAY_IDLE_STATE);
  digitalWrite(PIN_RELAY_TURN_FWD, relayTurnFwd ? RELAY_ACTIVE_STATE : RELAY_IDLE_STATE);
  digitalWrite(PIN_RELAY_TURN_REV, relayTurnRev ? RELAY_ACTIVE_STATE : RELAY_IDLE_STATE);
  digitalWrite(PIN_RELAY_EXHAUST, relayExhaust ? RELAY_ACTIVE_STATE : RELAY_IDLE_STATE);
}

void initHardware() {
  // Đặt trạng thái nghỉ trước khi cấu hình OUTPUT để tránh nháy relay lúc khởi động
  digitalWrite(PIN_SSR, LOW);
  pinMode(PIN_SSR, OUTPUT);

  digitalWrite(PIN_RELAY_HUMID, RELAY_IDLE_STATE);
  digitalWrite(PIN_RELAY_TURN_FWD, RELAY_IDLE_STATE);
  digitalWrite(PIN_RELAY_TURN_REV, RELAY_IDLE_STATE);
  digitalWrite(PIN_RELAY_EXHAUST, RELAY_IDLE_STATE);

  pinMode(PIN_RELAY_HUMID, OUTPUT);
  pinMode(PIN_RELAY_TURN_FWD, OUTPUT);
  pinMode(PIN_RELAY_TURN_REV, OUTPUT);
  pinMode(PIN_RELAY_EXHAUST, OUTPUT);

  dht.begin();
}

// ============================================================
// CONFIG PERSISTENCE (LittleFS)
// ============================================================
void setDefaultConfig() {
  strlcpy(cfg.wifiSsid, "", sizeof(cfg.wifiSsid));
  strlcpy(cfg.wifiPass, "", sizeof(cfg.wifiPass));

  cfg.incTempTarget = 37.6f;
  cfg.incHumMin = 52.0f;
  cfg.incHumMax = 55.0f;

  cfg.hatchTempTarget = 37.1f;
  cfg.hatchHumMin = 65.0f;
  cfg.hatchHumMax = 75.0f;

  cfg.turnIntervalMin = 120;
  cfg.turnDurationSec = 15;

  cfg.tempOffset = 0.0f;
  cfg.humOffset = 0.0f;

  cfg.kp = 35.0f;
  cfg.ki = 1.0f;
  cfg.kd = 15.0f;

  cfg.systemRunning = true;
  strlcpy(cfg.presetName, "Gà ta / Gà ri (21 ngày)", sizeof(cfg.presetName));
  cfg.totalDays = 21;
  cfg.hatchStartDay = 19;
  cfg.elapsedSec = 0;
  cfg.batchStartEpoch = 0;

  cfg.mqttEnabled = false;
  strlcpy(cfg.mqttHost, "", sizeof(cfg.mqttHost));
  cfg.mqttPort = 8883;
  strlcpy(cfg.mqttUser, "", sizeof(cfg.mqttUser));
  strlcpy(cfg.mqttPass, "", sizeof(cfg.mqttPass));
  strlcpy(cfg.mqttPrefix, "mayaptrung", sizeof(cfg.mqttPrefix));
}

void saveNetBackupToEeprom() {
  NetBackup cur;
  EEPROM.get(0, cur);

  NetBackup next{};
  next.magic = EEPROM_MAGIC;
  strlcpy(next.wifiSsid, cfg.wifiSsid, sizeof(next.wifiSsid));
  strlcpy(next.wifiPass, cfg.wifiPass, sizeof(next.wifiPass));
  next.mqttEnabled = cfg.mqttEnabled;
  strlcpy(next.mqttHost, cfg.mqttHost, sizeof(next.mqttHost));
  next.mqttPort = cfg.mqttPort;
  strlcpy(next.mqttUser, cfg.mqttUser, sizeof(next.mqttUser));
  strlcpy(next.mqttPass, cfg.mqttPass, sizeof(next.mqttPass));
  strlcpy(next.mqttPrefix, cfg.mqttPrefix, sizeof(next.mqttPrefix));

  if (memcmp(&cur, &next, sizeof(NetBackup)) != 0) {
    EEPROM.put(0, next);
    EEPROM.commit();
    Serial.println(F("[EEPROM] Da sao luu thong tin Wi-Fi & MQTT"));
  }
}

bool restoreNetBackupFromEeprom() {
  NetBackup bk;
  EEPROM.get(0, bk);
  if (bk.magic != EEPROM_MAGIC) return false;

  strlcpy(cfg.wifiSsid, bk.wifiSsid, sizeof(cfg.wifiSsid));
  strlcpy(cfg.wifiPass, bk.wifiPass, sizeof(cfg.wifiPass));
  cfg.mqttEnabled = bk.mqttEnabled;
  strlcpy(cfg.mqttHost, bk.mqttHost, sizeof(cfg.mqttHost));
  cfg.mqttPort = bk.mqttPort ? bk.mqttPort : 8883;
  strlcpy(cfg.mqttUser, bk.mqttUser, sizeof(cfg.mqttUser));
  strlcpy(cfg.mqttPass, bk.mqttPass, sizeof(cfg.mqttPass));
  strlcpy(cfg.mqttPrefix, strlen(bk.mqttPrefix) > 0 ? bk.mqttPrefix : "mayaptrung", sizeof(cfg.mqttPrefix));
  Serial.println(F("[EEPROM] Da khoi phuc thong tin Wi-Fi & MQTT tu EEPROM!"));
  return true;
}

bool saveConfig() {
  saveNetBackupToEeprom();
  File f = LittleFS.open("/config.json", "w");
  if (!f) {
    Serial.println(F("[FS] Failed to open /config.json for writing"));
    return false;
  }

  JsonDocument doc;
  doc["wifiSsid"] = cfg.wifiSsid;
  doc["wifiPass"] = cfg.wifiPass;
  doc["incTempTarget"] = cfg.incTempTarget;
  doc["incHumMin"] = cfg.incHumMin;
  doc["incHumMax"] = cfg.incHumMax;
  doc["hatchTempTarget"] = cfg.hatchTempTarget;
  doc["hatchHumMin"] = cfg.hatchHumMin;
  doc["hatchHumMax"] = cfg.hatchHumMax;
  doc["turnIntervalMin"] = cfg.turnIntervalMin;
  doc["turnDurationSec"] = cfg.turnDurationSec;
  doc["tempOffset"] = cfg.tempOffset;
  doc["humOffset"] = cfg.humOffset;
  doc["kp"] = cfg.kp;
  doc["ki"] = cfg.ki;
  doc["kd"] = cfg.kd;
  doc["systemRunning"] = cfg.systemRunning;
  doc["presetName"] = cfg.presetName;
  doc["totalDays"] = cfg.totalDays;
  doc["hatchStartDay"] = cfg.hatchStartDay;
  doc["elapsedSec"] = cfg.elapsedSec;
  doc["batchStartEpoch"] = cfg.batchStartEpoch;
  doc["mqttEnabled"] = cfg.mqttEnabled;
  doc["mqttHost"] = cfg.mqttHost;
  doc["mqttPort"] = cfg.mqttPort;
  doc["mqttUser"] = cfg.mqttUser;
  doc["mqttPass"] = cfg.mqttPass;
  doc["mqttPrefix"] = cfg.mqttPrefix;

  if (serializeJson(doc, f) == 0) {
    Serial.println(F("[FS] Failed to write config"));
    f.close();
    return false;
  }
  f.close();
  return true;
}

void loadConfig() {
  setDefaultConfig();
  if (!LittleFS.exists("/config.json")) {
    restoreNetBackupFromEeprom();
    saveConfig();
    return;
  }

  File f = LittleFS.open("/config.json", "r");
  if (!f) return;

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, f);
  f.close();
  if (err) {
    Serial.printf("[FS] JSON parse error: %s\n", err.c_str());
    return;
  }

  strlcpy(cfg.wifiSsid, doc["wifiSsid"] | "", sizeof(cfg.wifiSsid));
  strlcpy(cfg.wifiPass, doc["wifiPass"] | "", sizeof(cfg.wifiPass));
  cfg.incTempTarget = doc["incTempTarget"] | 37.6f;
  cfg.incHumMin = doc["incHumMin"] | 52.0f;
  cfg.incHumMax = doc["incHumMax"] | 55.0f;
  cfg.hatchTempTarget = doc["hatchTempTarget"] | 37.1f;
  cfg.hatchHumMin = doc["hatchHumMin"] | 65.0f;
  cfg.hatchHumMax = doc["hatchHumMax"] | 75.0f;
  cfg.turnIntervalMin = doc["turnIntervalMin"] | 120;
  cfg.turnDurationSec = doc["turnDurationSec"] | 15;
  cfg.tempOffset = doc["tempOffset"] | 0.0f;
  cfg.humOffset = doc["humOffset"] | 0.0f;
  cfg.kp = doc["kp"] | 35.0f;
  cfg.ki = doc["ki"] | 1.0f;
  cfg.kd = doc["kd"] | 15.0f;
  cfg.systemRunning = doc["systemRunning"] | true;
  strlcpy(cfg.presetName, doc["presetName"] | "Gà ta / Gà ri (21 ngày)", sizeof(cfg.presetName));
  cfg.totalDays = constrain((int)(doc["totalDays"] | 21), 5, 45);
  cfg.hatchStartDay = constrain((int)(doc["hatchStartDay"] | 19), 2, cfg.totalDays);
  cfg.elapsedSec = doc["elapsedSec"] | 0UL;
  cfg.batchStartEpoch = doc["batchStartEpoch"] | 0UL;

  cfg.mqttEnabled = doc["mqttEnabled"] | false;
  strlcpy(cfg.mqttHost, doc["mqttHost"] | "", sizeof(cfg.mqttHost));
  cfg.mqttPort = doc["mqttPort"] | 8883;
  strlcpy(cfg.mqttUser, doc["mqttUser"] | "", sizeof(cfg.mqttUser));
  strlcpy(cfg.mqttPass, doc["mqttPass"] | "", sizeof(cfg.mqttPass));
  strlcpy(cfg.mqttPrefix, doc["mqttPrefix"] | "mayaptrung", sizeof(cfg.mqttPrefix));
}

// ============================================================
// INCUBATION STAGE & SAFETY HELPERS
// ============================================================
uint8_t getCurrentDay() {
  uint32_t day = (cfg.elapsedSec / 86400UL) + 1;
  return (day > cfg.totalDays) ? cfg.totalDays : (uint8_t)day;
}

bool isHatchingStage() {
  return getCurrentDay() >= cfg.hatchStartDay;
}

float getActiveTempTarget() {
  return isHatchingStage() ? cfg.hatchTempTarget : cfg.incTempTarget;
}

float getActiveHumMin() {
  return isHatchingStage() ? cfg.hatchHumMin : cfg.incHumMin;
}

float getActiveHumMax() {
  return isHatchingStage() ? cfg.hatchHumMax : cfg.incHumMax;
}

const char* getAlarmStatus() {
  if (!sensorOk) return "SENSOR_FAULT";
  if (currentTemp >= getActiveTempTarget() + OVER_TEMP_MARGIN) return "OVER_TEMP";
  return "NONE";
}

// ============================================================
// SENSOR & CONTROL LOGIC
// ============================================================
bool updateSensor() {
  unsigned long now = millis();
  if (now - lastSensorReadMs < SENSOR_INTERVAL_MS) return false;
  lastSensorReadMs = now;

  static bool prevReadError = false;
  // Ep doc 1 lan moi chu ky (1000ms) thay vi bi cache 2000ms trong thu vien DHT
  if (dht.read(true)) {
    float t = dht.readTemperature(false, false);
    float h = dht.readHumidity(false);
    if (!isnan(t) && !isnan(h)) {
      currentTemp = t + cfg.tempOffset;
      currentHum = constrain(h + cfg.humOffset, 0.0f, 100.0f);
      if (prevReadError) {
        Serial.println(F("[DHT11] Da nhan lai tin hieu cam bien!"));
        prevReadError = false;
      }
      sensorOk = true;
      lastValidSensorMs = now;
      return true;
    }
  }

  if (!prevReadError) {
    Serial.println(F("[DHT11] ERROR: Khong doc duoc cam bien (NaN)! Kiem tra day D7 (GPIO13) / VCC / GND."));
    prevReadError = true;
  }
  if (now - lastValidSensorMs > SENSOR_TIMEOUT_MS) {
    if (sensorOk) Serial.println(F("[ALARM] MAT CAM BIEN > 10s -> Ngat gia nhiet khan cap!"));
    sensorOk = false;
  }
  return false;
}

void startEggTurn() {
  if (turnPhase == TURN_RUNNING) return;
  turnPhase = TURN_RUNNING;
  turnStartMs = millis();
  if (nextTurnIsFwd) {
    relayTurnRev = false;
    relayTurnFwd = true;
    Serial.printf("[TURN] Bat dau dao trung: CHIEU THUAN (R2=ON) trong %us\n", cfg.turnDurationSec);
  } else {
    relayTurnFwd = false;
    relayTurnRev = true;
    Serial.printf("[TURN] Bat dau dao trung: CHIEU NGHICH (R3=ON) trong %us\n", cfg.turnDurationSec);
  }
}

void updateAutoControl(bool newSample) {
  unsigned long now = millis();

  // 1. Bảo vệ an toàn tối đa (luôn ưu tiên kể cả khi lỗi cảm biến)
  if (!sensorOk) {
    ssrPowerPct = 0.0f;
    ssrState = false;
    relayHumid = false;
    relayExhaust = false;
    pidInitialized = false;
    return;
  }

  if (autoTuneActive) {
    if (!sensorOk || (now - atStartMs > AT_TIMEOUT_MS)) {
      autoTuneActive = false;
      ssrPowerPct = 0.0f;
      ssrState = false;
      snprintf(atStatusMsg, sizeof(atStatusMsg), "%s",
               !sensorOk ? "Lỗi cảm biến - Đã hủy" : "Quá thời gian 30p - Đã hủy");
      Serial.printf("[AUTOTUNE] Huy: %s\n", atStatusMsg);
      return;
    }

    if (currentTemp >= atSetpoint + OVER_TEMP_MARGIN) {
      ssrPowerPct = 0.0f;
      ssrState = false;
      relayExhaust = true;
      return;
    }
    relayExhaust = false;

    if (currentTemp > atPeakHigh) atPeakHigh = currentTemp;
    if (currentTemp < atPeakLow) atPeakLow = currentTemp;

    if (atHeating && currentTemp >= atSetpoint + atHysteresis) {
      atHeating = false;
      ssrPowerPct = 0.0f;
      ssrState = false;
      snprintf(atStatusMsg, sizeof(atStatusMsg), "Chu kỳ %u/%u (Đang hạ nhiệt)",
               atCycleCount, AT_TARGET_CYCLES);
    } else if (!atHeating && currentTemp <= atSetpoint - atHysteresis) {
      atHeating = true;
      ssrPowerPct = 100.0f;
      ssrState = true;
      atCycleCount++;

      if (atCycleCount > 1) {
        float amp = (atPeakHigh - atPeakLow) / 2.0f;
        if (amp < 0.05f) amp = 0.05f;
        atSumAmplitude += amp;
        atSumPeriodMs += (now - atLastCycleMs);
        Serial.printf("[AUTOTUNE] Chu ky %u/%u | Amp=%.2fC | T=%.1fs\n",
                      atCycleCount - 1, AT_TARGET_CYCLES, amp,
                      (now - atLastCycleMs) / 1000.0f);
      }

      atLastCycleMs = now;
      atPeakHigh = currentTemp;
      atPeakLow = currentTemp;

      if (atCycleCount >= AT_TARGET_CYCLES + 1) {
        float avgAmp = atSumAmplitude / (float)AT_TARGET_CYCLES;
        float puSec = (atSumPeriodMs / (float)AT_TARGET_CYCLES) / 1000.0f;
        if (puSec < 2.0f) puSec = 2.0f;
        float ku = (4.0f * 50.0f) / (PI * avgAmp);

        // Tyreus-Luyben tuning (ít vọt lố, tối ưu cho lò nhiệt / máy ấp)
        cfg.kp = constrain(roundf(0.45f * ku * 100.0f) / 100.0f, 1.0f, 500.0f);
        float ti = 2.2f * puSec;
        float td = puSec / 6.3f;
        cfg.ki = constrain(roundf((cfg.kp / ti) * 100.0f) / 100.0f, 0.01f, 50.0f);
        cfg.kd = constrain(roundf((cfg.kp * td) * 100.0f) / 100.0f, 0.0f, 500.0f);

        autoTuneActive = false;
        pidInitialized = false;
        pendingSaveConfig = true;
        snprintf(atStatusMsg, sizeof(atStatusMsg), "Hoàn tất! Kp=%.1f Ki=%.2f Kd=%.1f",
                 cfg.kp, cfg.ki, cfg.kd);
        Serial.printf("[AUTOTUNE] HOAN TAT! Ku=%.2f Pu=%.1fs -> Kp=%.2f Ki=%.2f Kd=%.2f\n",
                      ku, puSec, cfg.kp, cfg.ki, cfg.kd);
      } else {
        snprintf(atStatusMsg, sizeof(atStatusMsg), "Chu kỳ %u/%u (Đang gia nhiệt)",
                 atCycleCount, AT_TARGET_CYCLES);
      }
    } else {
      ssrPowerPct = atHeating ? 100.0f : 0.0f;
      ssrState = atHeating;
    }
    return;
  }

  float targetTemp = getActiveTempTarget();

  // Bảo vệ quá nhiệt
  if (currentTemp >= targetTemp + OVER_TEMP_MARGIN) {
    ssrPowerPct = 0.0f;
    ssrState = false;
    relayExhaust = true;
  } else {
    relayExhaust = false;

    // 2. PID cho SSR (băm xung chu kỳ PID_WINDOW_MS)
    if (!pidInitialized) {
      pidLastInput = currentTemp;
      pidIntegral = 0.0f;
      pidInitialized = true;
    }

    // Tính toán PID đồng bộ ngay khi có mẫu cảm biến mới (1s/lần)
    static unsigned long lastPidCalcMs = 0;
    if (newSample) {
      float dt = (lastPidCalcMs == 0) ? (SENSOR_INTERVAL_MS / 1000.0f) : ((now - lastPidCalcMs) / 1000.0f);
      if (dt <= 0.0f || dt > 10.0f) dt = 1.0f;
      lastPidCalcMs = now;

      float error = targetTemp - currentTemp;
      pidIntegral += cfg.ki * error * dt;
      pidIntegral = constrain(pidIntegral, 0.0f, 100.0f); // Anti-windup

      float dInput = (currentTemp - pidLastInput) / dt;
      pidLastInput = currentTemp;

      float output = (cfg.kp * error) + pidIntegral - (cfg.kd * dInput);
      ssrPowerPct = constrain(output, 0.0f, 100.0f);
    }

    // Time-proportional SSR switching
    if (now - pidWindowStartMs >= PID_WINDOW_MS) {
      pidWindowStartMs += PID_WINDOW_MS;
      if (now - pidWindowStartMs >= PID_WINDOW_MS) pidWindowStartMs = now;
    }
    unsigned long onTimeMs = (unsigned long)((ssrPowerPct / 100.0f) * PID_WINDOW_MS);
    ssrState = (now - pidWindowStartMs) < onTimeMs;
  }

  // 3. Điều khiển độ ẩm (Hysteresis)
  float hMin = getActiveHumMin();
  float hMax = getActiveHumMax();
  if (currentHum < hMin) {
    relayHumid = true;
  } else if (currentHum >= hMax) {
    relayHumid = false;
  }

  // 4. Điều khiển đảo trứng (Ngưng ở giai đoạn Nở: ngày 19-21)
  if (isHatchingStage()) {
    turnPhase = TURN_IDLE;
    relayTurnFwd = false;
    relayTurnRev = false;
  } else {
    if (turnPhase == TURN_RUNNING) {
      unsigned long durMs = (unsigned long)cfg.turnDurationSec * 1000UL;
      if (now - turnStartMs >= durMs) {
        relayTurnFwd = false;
        relayTurnRev = false;
        turnPhase = TURN_IDLE;
        lastTurnCompletedMs = now;
        nextTurnIsFwd = !nextTurnIsFwd;
        Serial.println(F("[TURN] Hoan tat dao trung -> R2=OFF, R3=OFF"));
      }
    } else {
      unsigned long intervalMs = (unsigned long)cfg.turnIntervalMin * 60000UL;
      if (intervalMs > 0 && (now - lastTurnCompletedMs >= intervalMs)) {
        startEggTurn();
      }
    }
  }
}

// ============================================================
// WEBSOCKET & HTTP API
// ============================================================
void buildStateJson(String& out) {
  JsonDocument doc;
  doc["temp"] = isnan(currentTemp) ? -99.0f : roundf(currentTemp * 10.0f) / 10.0f;
  doc["hum"] = isnan(currentHum) ? -1.0f : roundf(currentHum * 10.0f) / 10.0f;
  doc["sensorOk"] = sensorOk;

  doc["autoMode"] = autoMode;
  doc["running"] = cfg.systemRunning;
  doc["ssrPower"] = roundf(ssrPowerPct);
  doc["ssrOn"] = ssrState;

  JsonObject relays = doc["relays"].to<JsonObject>();
  relays["humid"] = relayHumid;
  relays["turnFwd"] = relayTurnFwd;
  relays["turnRev"] = relayTurnRev;
  relays["exhaust"] = relayExhaust;

  doc["day"] = getCurrentDay();
  doc["totalDays"] = cfg.totalDays;
  doc["hatchStartDay"] = cfg.hatchStartDay;
  doc["presetName"] = cfg.presetName;
  doc["stage"] = isHatchingStage() ? "HATCHING" : "INCUBATION";
  doc["elapsedSec"] = cfg.elapsedSec;
  doc["targetTemp"] = getActiveTempTarget();
  doc["targetHumMin"] = getActiveHumMin();
  doc["targetHumMax"] = getActiveHumMax();

  uint32_t nextTurnSec = 0;
  if (!isHatchingStage() && autoMode) {
    if (turnPhase == TURN_RUNNING) {
      nextTurnSec = 0;
    } else {
      unsigned long intervalMs = (unsigned long)cfg.turnIntervalMin * 60000UL;
      unsigned long elapsed = millis() - lastTurnCompletedMs;
      nextTurnSec = (elapsed < intervalMs) ? (intervalMs - elapsed) / 1000UL : 0;
    }
  }
  doc["nextTurnSec"] = nextTurnSec;
  doc["turning"] = (turnPhase == TURN_RUNNING);
  doc["alarm"] = getAlarmStatus();
  doc["uptimeSec"] = millis() / 1000UL;
  doc["ip"] = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  doc["ntpSynced"] = ntpSynced;
  doc["mqttConnected"] = mqttClient.connected();

  if (ntpSynced) {
    time_t nowT = time(nullptr);
    struct tm* ti = localtime(&nowT);
    char buf[24];
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d %02d/%02d",
             ti->tm_hour, ti->tm_min, ti->tm_sec, ti->tm_mday, ti->tm_mon + 1);
    doc["localTime"] = buf;
  } else {
    doc["localTime"] = "--";
  }

  JsonObject at = doc["autoTune"].to<JsonObject>();
  at["active"] = autoTuneActive;
  at["cycle"] = atCycleCount;
  at["totalCycles"] = AT_TARGET_CYCLES;
  at["setpoint"] = atSetpoint;
  at["status"] = atStatusMsg;

  // Gửi kèm cấu hình để form cài đặt luôn đồng bộ
  JsonObject s = doc["settings"].to<JsonObject>();
  s["wifiSsid"] = cfg.wifiSsid;
  s["incTempTarget"] = cfg.incTempTarget;
  s["incHumMin"] = cfg.incHumMin;
  s["incHumMax"] = cfg.incHumMax;
  s["hatchTempTarget"] = cfg.hatchTempTarget;
  s["hatchHumMin"] = cfg.hatchHumMin;
  s["hatchHumMax"] = cfg.hatchHumMax;
  s["turnIntervalMin"] = cfg.turnIntervalMin;
  s["turnDurationSec"] = cfg.turnDurationSec;
  s["tempOffset"] = cfg.tempOffset;
  s["humOffset"] = cfg.humOffset;
  s["kp"] = cfg.kp;
  s["ki"] = cfg.ki;
  s["kd"] = cfg.kd;
  s["presetName"] = cfg.presetName;
  s["totalDays"] = cfg.totalDays;
  s["hatchStartDay"] = cfg.hatchStartDay;
  s["mqttEnabled"] = cfg.mqttEnabled;
  s["mqttHost"] = cfg.mqttHost;
  s["mqttPort"] = cfg.mqttPort;
  s["mqttUser"] = cfg.mqttUser;
  s["mqttPrefix"] = cfg.mqttPrefix;

  serializeJson(doc, out);
}

void mqttPublishState() {
  if (!cfg.mqttEnabled || !mqttClient.connected()) return;
  String out;
  buildStateJson(out);
  String topic = String(cfg.mqttPrefix) + "/state";
  if (!mqttClient.publish(topic.c_str(), out.c_str(), true)) {
    Serial.printf("[MQTT] Publish FAILED! len=%u, state=%d\n", out.length(), mqttClient.state());
  }
}

void broadcastState() {
  if (ws.count() == 0) return;
  String out;
  buildStateJson(out);
  ws.textAll(out);
}

void processJsonCommand(const uint8_t* data, size_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, data, len)) return;

  const char* cmd = doc["cmd"] | "";

  if (strcmp(cmd, "set_running") == 0) {
    cfg.systemRunning = doc["running"] | true;
    if (!cfg.systemRunning) {
      ssrPowerPct = 0.0f;
      ssrState = false;
      relayHumid = false;
      relayTurnFwd = false;
      relayTurnRev = false;
      relayExhaust = false;
      turnPhase = TURN_IDLE;
      autoTuneActive = false;
      pidInitialized = false;
    } else if (ntpSynced) {
      cfg.batchStartEpoch = (uint32_t)time(nullptr) - cfg.elapsedSec;
    }
    pendingSaveConfig = true;
    Serial.printf("[SYS] He thong -> %s\n", cfg.systemRunning ? "DANG CHAY" : "DA DUNG");
  } else if (strcmp(cmd, "set_mode") == 0) {
    autoMode = doc["auto"] | true;
    if (!autoMode) {
      turnPhase = TURN_IDLE;
      if (autoTuneActive) {
        autoTuneActive = false;
        snprintf(atStatusMsg, sizeof(atStatusMsg), "Đã dừng (chuyển thủ công)");
      }
    }
    Serial.printf("[CMD] Chuyen che do -> %s\n", autoMode ? "TU DONG (AUTO)" : "THU CONG (MANUAL)");
  } else if (strcmp(cmd, "start_autotune") == 0) {
    if (!sensorOk) {
      snprintf(atStatusMsg, sizeof(atStatusMsg), "Lỗi cảm biến, không thể Auto-Tune");
    } else {
      autoMode = true;
      autoTuneActive = true;
      atSetpoint = doc["setpoint"] | getActiveTempTarget();
      atHeating = (currentTemp < atSetpoint);
      atCycleCount = 0;
      atPeakHigh = currentTemp;
      atPeakLow = currentTemp;
      atSumAmplitude = 0.0f;
      atSumPeriodMs = 0;
      atLastCycleMs = millis();
      atStartMs = millis();
      ssrPowerPct = atHeating ? 100.0f : 0.0f;
      ssrState = atHeating;
      snprintf(atStatusMsg, sizeof(atStatusMsg), "Đang chạy Auto-Tune quanh %.1f°C...", atSetpoint);
      Serial.printf("[AUTOTUNE] Bat dau Auto-Tune quanh %.1fC\n", atSetpoint);
    }
  } else if (strcmp(cmd, "stop_autotune") == 0) {
    autoTuneActive = false;
    pidInitialized = false;
    snprintf(atStatusMsg, sizeof(atStatusMsg), "Đã dừng bởi người dùng");
    Serial.println(F("[AUTOTUNE] Nguoi dung da dung Auto-Tune"));
  } else if (strcmp(cmd, "manual_control") == 0) {
    if (!autoMode && cfg.systemRunning) {
      const char* target = doc["target"] | "";
      bool state = doc["state"] | false;
      if (strcmp(target, "ssr") == 0) {
        ssrState = state;
        ssrPowerPct = state ? 100.0f : 0.0f;
      } else if (strcmp(target, "humid") == 0) {
        relayHumid = state;
      } else if (strcmp(target, "turn_fwd") == 0) {
        if (state) relayTurnRev = false;
        relayTurnFwd = state;
      } else if (strcmp(target, "turn_rev") == 0) {
        if (state) relayTurnFwd = false;
        relayTurnRev = state;
      } else if (strcmp(target, "exhaust") == 0) {
        relayExhaust = state;
      }
      Serial.printf("[MANUAL] %s -> %s\n", target, state ? "ON" : "OFF");
    }
  } else if (strcmp(cmd, "turn_now") == 0) {
    if (cfg.systemRunning && autoMode && !isHatchingStage()) {
      Serial.println(F("[CMD] Nguoi dung bam DAO TRUNG NGAY"));
      startEggTurn();
    }
  } else if (strcmp(cmd, "new_batch") == 0) {
    cfg.elapsedSec = 0;
    if (ntpSynced) {
      cfg.batchStartEpoch = (uint32_t)time(nullptr);
    } else {
      cfg.batchStartEpoch = 0;
    }
    pendingSaveConfig = true;
    Serial.printf("[CMD] Khoi tao ME AP MOI (Ngay 1/%u)\n", cfg.totalDays);
  } else if (strcmp(cmd, "set_day") == 0) {
    uint8_t d = constrain((int)(doc["day"] | 1), 1, cfg.totalDays);
    cfg.elapsedSec = (uint32_t)(d - 1) * 86400UL;
    if (ntpSynced) {
      cfg.batchStartEpoch = (uint32_t)time(nullptr) - cfg.elapsedSec;
    }
    pendingSaveConfig = true;
    Serial.printf("[CMD] Dat ngay ap -> Ngay %u/%u\n", d, cfg.totalDays);
  } else if (strcmp(cmd, "apply_preset") == 0) {
    if (doc["presetName"].is<const char*>()) {
      strlcpy(cfg.presetName, doc["presetName"], sizeof(cfg.presetName));
    }
    cfg.totalDays = constrain((int)(doc["totalDays"] | cfg.totalDays), 5, 45);
    cfg.hatchStartDay = constrain((int)(doc["hatchStartDay"] | cfg.hatchStartDay), 2, cfg.totalDays);
    cfg.incTempTarget = doc["incTempTarget"] | cfg.incTempTarget;
    cfg.incHumMin = doc["incHumMin"] | cfg.incHumMin;
    cfg.incHumMax = doc["incHumMax"] | cfg.incHumMax;
    cfg.hatchTempTarget = doc["hatchTempTarget"] | cfg.hatchTempTarget;
    cfg.hatchHumMin = doc["hatchHumMin"] | cfg.hatchHumMin;
    cfg.hatchHumMax = doc["hatchHumMax"] | cfg.hatchHumMax;
    cfg.turnIntervalMin = constrain((int)(doc["turnIntervalMin"] | cfg.turnIntervalMin), 1, 1440);
    if (doc["resetBatch"] | false) {
      cfg.elapsedSec = 0;
      cfg.batchStartEpoch = ntpSynced ? (uint32_t)time(nullptr) : 0;
    }
    pendingSaveConfig = true;
    Serial.printf("[PRESET] Ap dung: %s (%u ngay, no tu ngay %u) | Ap=%.1fC, No=%.1fC\n",
                  cfg.presetName, cfg.totalDays, cfg.hatchStartDay,
                  cfg.incTempTarget, cfg.hatchTempTarget);
  } else if (strcmp(cmd, "save_settings") == 0) {
    if (doc["wifiSsid"].is<const char*>()) {
      strlcpy(cfg.wifiSsid, doc["wifiSsid"], sizeof(cfg.wifiSsid));
    }
    if (doc["wifiPass"].is<const char*>() && strlen(doc["wifiPass"]) > 0) {
      strlcpy(cfg.wifiPass, doc["wifiPass"], sizeof(cfg.wifiPass));
    }
    cfg.incTempTarget = doc["incTempTarget"] | cfg.incTempTarget;
    cfg.incHumMin = doc["incHumMin"] | cfg.incHumMin;
    cfg.incHumMax = doc["incHumMax"] | cfg.incHumMax;
    cfg.hatchTempTarget = doc["hatchTempTarget"] | cfg.hatchTempTarget;
    cfg.hatchHumMin = doc["hatchHumMin"] | cfg.hatchHumMin;
    cfg.hatchHumMax = doc["hatchHumMax"] | cfg.hatchHumMax;
    cfg.turnIntervalMin = constrain((int)(doc["turnIntervalMin"] | cfg.turnIntervalMin), 1, 1440);
    cfg.turnDurationSec = constrain((int)(doc["turnDurationSec"] | cfg.turnDurationSec), 1, 300);
    cfg.tempOffset = doc["tempOffset"] | cfg.tempOffset;
    cfg.humOffset = doc["humOffset"] | cfg.humOffset;
    cfg.kp = doc["kp"] | cfg.kp;
    cfg.ki = doc["ki"] | cfg.ki;
    cfg.kd = doc["kd"] | cfg.kd;
    if (doc["totalDays"].is<int>()) cfg.totalDays = constrain((int)doc["totalDays"], 5, 45);
    if (doc["hatchStartDay"].is<int>()) cfg.hatchStartDay = constrain((int)doc["hatchStartDay"], 2, cfg.totalDays);
    if (doc["presetName"].is<const char*>()) strlcpy(cfg.presetName, doc["presetName"], sizeof(cfg.presetName));

    if (doc["mqttEnabled"].is<bool>()) cfg.mqttEnabled = doc["mqttEnabled"];
    if (doc["mqttHost"].is<const char*>()) strlcpy(cfg.mqttHost, doc["mqttHost"], sizeof(cfg.mqttHost));
    if (doc["mqttPort"].is<uint16_t>() || doc["mqttPort"].is<int>()) cfg.mqttPort = doc["mqttPort"] | 8883;
    if (doc["mqttUser"].is<const char*>()) strlcpy(cfg.mqttUser, doc["mqttUser"], sizeof(cfg.mqttUser));
    if (doc["mqttPass"].is<const char*>() && strlen(doc["mqttPass"]) > 0) {
      strlcpy(cfg.mqttPass, doc["mqttPass"], sizeof(cfg.mqttPass));
    }
    if (doc["mqttPrefix"].is<const char*>() && strlen(doc["mqttPrefix"]) > 0) {
      strlcpy(cfg.mqttPrefix, doc["mqttPrefix"], sizeof(cfg.mqttPrefix));
    }
    if (mqttClient.connected()) mqttClient.disconnect();

    pendingSaveConfig = true;
    Serial.printf("[CMD] Da luu cai dat: Ap=%.1fC (%.0f-%.0f%%), No=%.1fC (%.0f-%.0f%%), Dao=%um/%us\n",
                  cfg.incTempTarget, cfg.incHumMin, cfg.incHumMax,
                  cfg.hatchTempTarget, cfg.hatchHumMin, cfg.hatchHumMax,
                  cfg.turnIntervalMin, cfg.turnDurationSec);
  } else if (strcmp(cmd, "reboot") == 0) {
    Serial.println(F("[CMD] Khoi dong lai ESP8266 theo yeu cau..."));
    saveConfig();
    delay(200);
    ESP.restart();
  }

  applyOutputs();
  broadcastState();
  mqttPublishState();
}

void handleWsMessage(void* arg, uint8_t* data, size_t len) {
  AwsFrameInfo* info = (AwsFrameInfo*)arg;
  if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
    processJsonCommand(data, len);
  }
}

void mqttPublishHaDiscovery() {
  String prefix = String(cfg.mqttPrefix);
  String stateTopic = prefix + "/state";
  auto pubSensor = [&](const char* id, const char* name, const char* unit, const char* devClass, const char* valTpl) {
    JsonDocument doc;
    doc["name"] = name;
    doc["uniq_id"] = String("mayaptrung_") + id;
    doc["stat_t"] = stateTopic;
    doc["val_tpl"] = valTpl;
    if (unit) doc["unit_of_meas"] = unit;
    if (devClass) doc["dev_cla"] = devClass;
    JsonObject dev = doc["dev"].to<JsonObject>();
    dev["ids"][0] = "esp8266_incubator";
    dev["name"] = "Máy Ấp Trứng ESP8266";
    String payload;
    serializeJson(doc, payload);
    String discTopic = String("homeassistant/sensor/mayaptrung_") + id + "/config";
    mqttClient.publish(discTopic.c_str(), payload.c_str(), true);
  };

  pubSensor("temp", "Nhiệt độ buồng ấp", "°C", "temperature", "{{ value_json.temp }}");
  pubSensor("hum", "Độ ẩm buồng ấp", "%", "humidity", "{{ value_json.hum }}");
  pubSensor("ssr", "Công suất gia nhiệt", "%", nullptr, "{{ value_json.ssrPower }}");
  pubSensor("day", "Ngày ấp", "ngày", nullptr, "{{ value_json.day }}");
}

void handleMqtt() {
  if (!cfg.mqttEnabled || strlen(cfg.mqttHost) == 0 || WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (!mqttClient.connected()) {
    unsigned long now = millis();
    if (now - lastMqttAttemptMs < 10000UL) return;
    lastMqttAttemptMs = now;

    if (cfg.mqttPort == 8883) {
      mqttTlsClient.setInsecure();
      mqttTlsClient.setBufferSizes(2048, 1024);
      mqttClient.setClient(mqttTlsClient);
    } else {
      mqttClient.setClient(mqttPlainClient);
    }
    mqttClient.setServer(cfg.mqttHost, cfg.mqttPort);
    mqttClient.setBufferSize(2048);
    mqttClient.setCallback([](char* topic, byte* payload, unsigned int length) {
      Serial.printf("[MQTT] Nhan lenh tu topic %s\n", topic);
      processJsonCommand(payload, length);
    });

    String clientId = "ESP8266_Incubator_" + String(ESP.getChipId(), HEX);
    bool ok = (strlen(cfg.mqttUser) > 0)
                  ? mqttClient.connect(clientId.c_str(), cfg.mqttUser, cfg.mqttPass)
                  : mqttClient.connect(clientId.c_str());

    if (ok) {
      String cmdTopic = String(cfg.mqttPrefix) + "/cmd";
      mqttClient.subscribe(cmdTopic.c_str());
      Serial.printf("[MQTT] Ket noi thanh cong (%s:%u) | Sub: %s\n",
                    cfg.mqttHost, cfg.mqttPort, cmdTopic.c_str());
      mqttPublishHaDiscovery();
      mqttPublishState();
    } else {
      Serial.printf("[MQTT] Ket noi that bai (rc=%d)\n", mqttClient.state());
    }
  } else {
    mqttClient.loop();
    unsigned long now = millis();
    if (now - lastMqttPubMs >= 3000UL) {
      lastMqttPubMs = now;
      mqttPublishState();
    }
  }
}

void updateNtp() {
  if (WiFi.status() != WL_CONNECTED) return;
  time_t nowT = time(nullptr);
  if (nowT > 1700000000UL) {
    if (!ntpSynced) {
      ntpSynced = true;
      if (!cfg.systemRunning || cfg.batchStartEpoch == 0 || cfg.batchStartEpoch > (uint32_t)nowT) {
        cfg.batchStartEpoch = (uint32_t)nowT - cfg.elapsedSec;
        pendingSaveConfig = true;
      } else {
        cfg.elapsedSec = (uint32_t)nowT - cfg.batchStartEpoch;
      }
      Serial.printf("[NTP] Da dong bo gio VN! Ngay ap hien tai: %u/%u\n", getCurrentDay(), cfg.totalDays);
    } else if (cfg.systemRunning && cfg.batchStartEpoch > 0 && (uint32_t)nowT >= cfg.batchStartEpoch) {
      cfg.elapsedSec = (uint32_t)nowT - cfg.batchStartEpoch;
    }
  }
}

void setupWiFi() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(true);
  WiFi.softAP(DEFAULT_AP_SSID, DEFAULT_AP_PASS);
  Serial.printf("[WiFi] AP started: %s | IP: %s\n",
                DEFAULT_AP_SSID, WiFi.softAPIP().toString().c_str());

  if (strlen(cfg.wifiSsid) > 0) {
    Serial.printf("[WiFi] Connecting to STA: %s\n", cfg.wifiSsid);
    WiFi.begin(cfg.wifiSsid, cfg.wifiPass);
    unsigned long start = millis();
    // Chờ tối đa 3s lúc boot để nếu mất Wi-Fi thì máy vẫn vào chế độ ấp ngay lập tức
    while (WiFi.status() != WL_CONNECTED && millis() - start < 3000) {
      delay(200);
    }
    if (WiFi.status() == WL_CONNECTED) {
      wasWifiConnected = true;
      Serial.printf("[WiFi] Connected! IP: %s\n", WiFi.localIP().toString().c_str());
      configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
    } else {
      wasWifiConnected = false;
      Serial.println(F("[WiFi] Chua co Wi-Fi -> Van hoat dong Offline & tu dong quet ket noi lai..."));
    }
  }

  if (MDNS.begin(MDNS_HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("[mDNS] http://%s.local\n", MDNS_HOSTNAME);
  }
}

void handleWiFiReconnect() {
  if (strlen(cfg.wifiSsid) == 0) return;

  if (WiFi.status() == WL_CONNECTED) {
    if (!wasWifiConnected) {
      wasWifiConnected = true;
      wifiScanPending = false;
      lastMqttAttemptMs = 0; // Đẩy trạng thái lên MQTT ngay lập tức khi có Wi-Fi lại
      Serial.printf("[WiFi] Da ket noi lai thanh cong! IP: %s\n", WiFi.localIP().toString().c_str());
      configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
    }
    return;
  }

  if (wasWifiConnected) {
    wasWifiConnected = false;
    if (mqttClient.connected()) mqttClient.disconnect();
    Serial.println(F("[WiFi] Mat ket noi Wi-Fi! He thong van tiep tuc chay Offline & dem thoi gian..."));
  }

  if (wifiScanPending) {
    int n = WiFi.scanComplete();
    if (n >= 0) {
      bool found = false;
      int bestRssi = -120;
      for (int i = 0; i < n; i++) {
        if (WiFi.SSID(i) == String(cfg.wifiSsid)) {
          found = true;
          bestRssi = WiFi.RSSI(i);
          break;
        }
      }
      WiFi.scanDelete();
      wifiScanPending = false;
      if (found) {
        Serial.printf("[WiFi] Quet thay '%s' (%d dBm) -> Dang ket noi lai...\n", cfg.wifiSsid, bestRssi);
        WiFi.begin(cfg.wifiSsid, cfg.wifiPass);
      } else {
        Serial.printf("[WiFi] Quet xong (%d mang), chua thay '%s'\n", n, cfg.wifiSsid);
      }
    } else if (n == WIFI_SCAN_FAILED) {
      wifiScanPending = false;
    }
    return;
  }

  unsigned long now = millis();
  if (now - lastWifiCheckMs >= 30000UL) {
    lastWifiCheckMs = now;
    WiFi.scanNetworks(true);
    wifiScanPending = true;
  }
}

void setupWebServer() {
  ws.onEvent([](AsyncWebSocket* serverPtr, AsyncWebSocketClient* client,
                AwsEventType type, void* arg, uint8_t* data, size_t len) {
    if (type == WS_EVT_CONNECT) {
      Serial.printf("[WS] Client #%u ket noi (%s)\n", client->id(), client->remoteIP().toString().c_str());
      broadcastState();
    } else if (type == WS_EVT_DISCONNECT) {
      Serial.printf("[WS] Client #%u ngat ket noi\n", client->id());
    } else if (type == WS_EVT_DATA) {
      handleWsMessage(arg, data, len);
    }
  });

  server.addHandler(&ws);
  server.on("/api/wifi_scan", HTTP_GET, [](AsyncWebServerRequest* req) {
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) {
      req->send(200, "application/json", "{\"scanning\":true}");
      return;
    }
    if (n < 0) {
      WiFi.scanNetworks(true);
      req->send(200, "application/json", "{\"scanning\":true}");
      return;
    }
    JsonDocument doc;
    doc["scanning"] = false;
    JsonArray arr = doc["networks"].to<JsonArray>();
    for (int i = 0; i < n && i < 15; i++) {
      JsonObject o = arr.add<JsonObject>();
      o["ssid"] = WiFi.SSID(i);
      o["rssi"] = WiFi.RSSI(i);
      o["open"] = (WiFi.encryptionType(i) == ENC_TYPE_NONE);
    }
    WiFi.scanDelete();
    String out;
    serializeJson(doc, out);
    req->send(200, "application/json", out);
  });
  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.onNotFound([](AsyncWebServerRequest* req) {
    req->redirect("/");
  });
  server.begin();
}

// ============================================================
// ARDUINO ENTRYPOINTS
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("\n=== ESP8266 EGG INCUBATOR ==="));

  initHardware();
  EEPROM.begin(sizeof(NetBackup) + 16);

  if (!LittleFS.begin()) {
    Serial.println(F("[FS] LittleFS mount failed, formatting..."));
    LittleFS.format();
    LittleFS.begin();
  }
  loadConfig();

  setupWiFi();
  setupWebServer();

  ArduinoOTA.setHostname(MDNS_HOSTNAME);
  ArduinoOTA.begin();

  lastValidSensorMs = millis();
  lastTurnCompletedMs = millis();
  lastSecTickMs = millis();
  lastConfigSaveMs = millis();
  pidWindowStartMs = millis();

  ESP.wdtEnable(WDTO_8S);
}

void loop() {
  ESP.wdtFeed();
  ArduinoOTA.handle();
  MDNS.update();
  ws.cleanupClients();
  handleWiFiReconnect();
  updateNtp();
  handleMqtt();

  bool newSample = updateSensor();

  if (!cfg.systemRunning) {
    ssrPowerPct = 0.0f;
    ssrState = false;
    relayHumid = false;
    relayTurnFwd = false;
    relayTurnRev = false;
    relayExhaust = false;
    turnPhase = TURN_IDLE;
    pidInitialized = false;
  } else if (autoMode) {
    updateAutoControl(newSample);
  }
  applyOutputs();

  if (newSample) {
    // Chỉ in ra Serial khi có sự kiện thay đổi trạng thái hoặc nhiệt/ẩm/SSR biến thiên đáng kể
    static bool hasLogged = false;
    static float prevTemp = 0.0f, prevHum = 0.0f, prevSsr = -1.0f;
    static bool prevR1 = false, prevR2 = false, prevR3 = false, prevR4 = false;
    static bool prevAuto = true, prevSensorOk = false, prevRun = true;
    static uint8_t prevDay = 0;

    uint8_t curDay = getCurrentDay();
    bool changed = !hasLogged ||
                   prevR1 != relayHumid || prevR2 != relayTurnFwd ||
                   prevR3 != relayTurnRev || prevR4 != relayExhaust ||
                   prevAuto != autoMode || prevSensorOk != sensorOk ||
                   prevRun != cfg.systemRunning ||
                   prevDay != curDay ||
                   fabsf(currentTemp - prevTemp) >= 0.5f ||
                   fabsf(currentHum - prevHum) >= 2.0f ||
                   fabsf(ssrPowerPct - prevSsr) >= 5.0f;

    if (changed) {
      hasLogged = true;
      prevTemp = currentTemp;
      prevHum = currentHum;
      prevSsr = ssrPowerPct;
      prevR1 = relayHumid;
      prevR2 = relayTurnFwd;
      prevR3 = relayTurnRev;
      prevR4 = relayExhaust;
      prevAuto = autoMode;
      prevSensorOk = sensorOk;
      prevRun = cfg.systemRunning;
      prevDay = curDay;

      Serial.printf("[STATUS] %s | Day %u/%u (%s) | T:%.1f/%.1fC H:%.1f/%.0f-%.0f%% | SSR:%.0f%%(%s) | R1:%s R2:%s R3:%s R4:%s | Mode:%s\n",
                    cfg.systemRunning ? "RUN" : "STOP",
                    curDay, cfg.totalDays, isHatchingStage() ? "NO" : "AP",
                    currentTemp, getActiveTempTarget(),
                    currentHum, getActiveHumMin(), getActiveHumMax(),
                    ssrPowerPct, ssrState ? "ON" : "OFF",
                    relayHumid ? "ON" : "OFF",
                    relayTurnFwd ? "ON" : "OFF",
                    relayTurnRev ? "ON" : "OFF",
                    relayExhaust ? "ON" : "OFF",
                    autoMode ? "AUTO" : "MANUAL");
    }
    lastBroadcastMs = millis();
    broadcastState();
  }

  unsigned long now = millis();

  // Đếm giây cho chu kỳ ấp (chỉ đếm khi hệ thống đang chạy)
  if (now - lastSecTickMs >= 1000UL) {
    lastSecTickMs += 1000UL;
    if (cfg.systemRunning) {
      cfg.elapsedSec++;
    }
  }

  // Fallback broadcast nếu không có mẫu mới
  if (now - lastBroadcastMs >= 1000UL) {
    lastBroadcastMs = now;
    broadcastState();
  }

  // Lưu cấu hình khi có thay đổi hoặc định kỳ mỗi 10 phút
  if (pendingSaveConfig || (now - lastConfigSaveMs >= SAVE_INTERVAL_MS)) {
    pendingSaveConfig = false;
    lastConfigSaveMs = now;
    saveConfig();
  }
}
