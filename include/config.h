#pragma once

#include <Arduino.h>

// ============================================================
// PINOUT CONFIGURATION - NodeMCU ESP8266 (ESP-12E)
// ============================================================
// SSR (Active-HIGH): D8 (GPIO15) has onboard 10k pull-down,
// ensuring SSR stays OFF during boot/reset.
#define PIN_SSR             D8  // GPIO15

// 4-Channel Relay Module (Active-LOW: LOW = ON, HIGH = OFF)
#define RELAY_ACTIVE_STATE  LOW
#define RELAY_IDLE_STATE    HIGH

#define PIN_RELAY_HUMID     D1  // GPIO5  - Kênh 1: Phun sương / tạo ẩm
#define PIN_RELAY_TURN_FWD  D2  // GPIO4  - Kênh 2: Đảo trứng chiều thuận
#define PIN_RELAY_TURN_REV  D5  // GPIO14 - Kênh 3: Đảo trứng chiều nghịch
#define PIN_RELAY_EXHAUST   D6  // GPIO12 - Kênh 4: Quạt xả quá nhiệt / thông gió

// Temperature & Humidity Sensor (DHT11)
#define PIN_DHT             D7  // GPIO13
#define DHT_TYPE            DHT11

// ============================================================
// DEFAULT INCUBATION & SAFETY PARAMETERS
// ============================================================
#define DEFAULT_AP_SSID     "MayApTrung-ESP8266"
#define DEFAULT_AP_PASS     "12345678"
#define MDNS_HOSTNAME       "mayaptrung"

#define PID_WINDOW_MS       1000UL   // Chu kỳ băm xung SSR (1 giây - phản ứng nhanh gấp đôi)
#define SENSOR_INTERVAL_MS  1000UL   // Chu kỳ đọc DHT11 (1 giây - tối đa theo datasheet DHT11)
#define SENSOR_TIMEOUT_MS   10000UL  // Mất cảm biến quá 10s -> ngắt nhiệt khẩn cấp
#define OVER_TEMP_MARGIN    1.2f     // Quá nhiệt = target + 1.2°C (mặc định ~38.8°C)
#define TURN_DEADTIME_MS    500UL    // Thời gian trễ khóa chéo giữa đảo thuận/nghịch
#define SAVE_INTERVAL_MS    600000UL // Tự động lưu tiến độ ấp mỗi 10 phút

struct IncubatorConfig {
  // Wi-Fi STA (tùy chọn)
  char wifiSsid[33];
  char wifiPass[65];

  // Giai đoạn 1: Ấp (Ngày 1 - 18)
  float incTempTarget;
  float incHumMin;
  float incHumMax;

  // Giai đoạn 2: Nở (Ngày 19 - 21)
  float hatchTempTarget;
  float hatchHumMin;
  float hatchHumMax;

  // Đảo trứng
  uint16_t turnIntervalMin; // Chu kỳ đảo (phút)
  uint16_t turnDurationSec; // Thời gian chạy motor mỗi lần đảo (giây)

  // Hiệu chuẩn cảm biến (Offset)
  float tempOffset;
  float humOffset;

  // Hệ số PID
  float kp;
  float ki;
  float kd;

  // Công thức & Tiến độ mẻ ấp
  bool systemRunning;       // Trạng thái Chạy / Dừng hệ thống
  char presetName[33];
  uint8_t totalDays;        // Tổng số ngày ấp (Gà=21, Vịt=28, Ngan=35, Cút=17...)
  uint8_t hatchStartDay;    // Ngày bắt đầu giai đoạn nở (ngưng đảo trứng)
  uint32_t elapsedSec;
  uint32_t batchStartEpoch; // Unix timestamp khi bắt đầu mẻ (dùng cho NTP)

  // Cấu hình MQTT (HiveMQ Cloud / Home Assistant)
  bool mqttEnabled;
  char mqttHost[65];
  uint16_t mqttPort;
  char mqttUser[33];
  char mqttPass[65];
  char mqttPrefix[33];
};
