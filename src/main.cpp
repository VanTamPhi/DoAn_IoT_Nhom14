#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h> // 1. THƯ VIỆN WATCHDOG TIMER PHẦN CỨNG ESP32

// Thời gian Timeout của Watchdog Timer (10 giây nếu hệ thống bị treo)
#define WDT_TIMEOUT 10

// Nếu chạy trên phần cứng thật có thẻ BLE thật, đặt USE_REAL_BLE = 1
// Mặc định = 0 để chạy chế độ Mô phỏng khớp 100% với kịch bản và đồ án Wokwi trong báo cáo
#define USE_REAL_BLE 0

#if USE_REAL_BLE
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#endif

// ==========================================
// 1. CẤU HÌNH PHẦN CỨNG (Bảng 3.1 & Bảng 3.9)
// ==========================================
#define MANUAL_DEMO_MODE 1  // 1: Bấm nút thủ công để demo | 0: Chạy kịch bản tự động 80s/120s

#define LED_PIN        26   // Đèn LED đỏ báo trạng thái (Bảng 3.1)
#define BUZ_PIN        27   // Còi Buzzer báo động (Bảng 3.1)
#define BTN_WIFI_PIN   25   // Nút nhấn giả lập rớt Wi-Fi (Bảng 3.9)
#define BTN_MQTT_PIN   33   // Nút nhấn giả lập rớt MQTT (Bảng 3.9)
#define BTN_WEAK_PIN   32   // Nút nhấn bật/tắt giả lập RSSI yếu (-90 dBm)
#define BTN_LOST_PIN   14   // Nút nhấn bật/tắt giả lập Mất tín hiệu BLE

// ==========================================
// 2. CẤU HÌNH MẠNG & MQTT (Bảng 3.6 & Bảng 3.7)
// ==========================================
const char* WIFI_SSID     = "Wokwi-GUEST";
const char* WIFI_PASS     = "";
const int   WIFI_CHANNEL  = 6;

const char* MQTT_HOST     = "broker.hivemq.com";
const int   MQTT_PORT     = 1883;

const char* TOPIC_STATUS  = "home/beacon/status";
const char* TOPIC_CMD     = "home/beacon/cmd";

WiFiClient   wifiClient;
PubSubClient mqttClient(wifiClient);
char         clientId[32];

// ==========================================
// 3. THÔNG SỐ VẬN HÀNH & BỘ LỌC (Bảng 3.4 & Bảng 3.10)
// ==========================================
const unsigned long PERIOD_MS          = 1000;   // Chu kỳ đọc và in kết quả: 1 giây
const int           WINDOW             = 5;      // Số mẫu bộ lọc Moving Average
const int           RSSI_THRESHOLD     = -85;    // Ngưỡng RSSI yếu (-85 dBm)
const int           RSSI_CLEAR         = -82;    // Ngưỡng tắt báo động (-82 dBm)
const unsigned long ALARM_DELAY_MS     = 5000;   // Thời gian yếu liên tục để báo động (5s)
const unsigned long LOST_TIMEOUT_MS    = 5000;   // Thời gian mất gói để coi là mất tín hiệu (5s)

const unsigned long WIFI_RETRY_MIN     = 10000;  // 10 giây
const unsigned long WIFI_RETRY_MAX     = 20000;  // 20 giây
const unsigned long MQTT_RETRY_MIN     = 3000;   // 3 giây
const unsigned long MQTT_RETRY_MAX     = 15000;  // 15 giây

const unsigned long WIFI_DROP_MS       = 10000;  // Giả lập ngắt Wi-Fi 10 giây
const unsigned long MQTT_DROP_MS       = 6000;   // Giả lập ngắt MQTT 6 giây
const unsigned long AUTO_CYCLE_MS      = 120000; // Chu kỳ tự động rớt mạng 120 giây
const unsigned long AUTO_WIFI_DROP_AT  = 30000;  // Giây thứ 30 sau kết nối đầu tiên
const unsigned long AUTO_MQTT_DROP_AT  = 80000;  // Giây thứ 80 sau kết nối đầu tiên

// ==========================================
// 4. THÔNG TIN THẺ IBEACON MỤC TIÊU (Bảng 3.3)
// ==========================================
const char* TARGET_MAC      = "AA:BB:CC:DD:EE:01";
const char* TARGET_UUID     = "e2c56db5-dffb-48d2-b060-d0f5a71096e0";
const uint16_t TARGET_MAJOR = 1;
const uint16_t TARGET_MINOR = 1;
const int8_t TARGET_TXPOWER = -59;

// ==========================================
// 5. BIẾN TRẠNG THÁI HỆ THỐNG
// ==========================================
// Bộ lọc Moving Average
int   rssiSamples[WINDOW];
int   sampleHead   = 0;
int   sampleCount  = 0;

// Trạng thái theo dõi Beacon
unsigned long lastPacketTime = 0;
unsigned long weakStartTime  = 0;
bool          alarmActive    = false;
bool          forceAlarmOn   = false;
bool          forceAlarmOff  = false;

// Trạng thái giả lập thủ công (MANUAL_DEMO_MODE == 1)
bool          manualWeakMode     = false;
bool          manualLostMode     = false;
int           lastBtnWeakState   = HIGH;
int           lastBtnLostState   = HIGH;
unsigned long lastBtnWeakTime    = 0;
unsigned long lastBtnLostTime    = 0;

// Trạng thái mạng & Tự kết nối lại (Non-blocking)
bool          wifiTungOK        = false;
bool          daThuWifi         = false;
unsigned long lanThuWifi        = 0;
unsigned long choWifi           = WIFI_RETRY_MIN;
int           solanWifi         = 0;
bool          daKetNoiLanDau    = false;
unsigned long chanWifiDen       = 0;

bool          mqttTungOK        = false;
bool          daThuMqtt         = false;
unsigned long lanThuMqtt        = 0;
unsigned long choMqtt           = MQTT_RETRY_MIN;
int           solanMqtt         = 0;
unsigned long chanMqttDen       = 0;

unsigned long mocTuDong         = 0;
bool          daRotWifiTuDong   = false;
bool          daRotMqttTuDong   = false;
unsigned long chuKyTuDongHienTai= 0;

unsigned long lastPeriodTime    = 0;

// ==========================================
// 6. CÁC HÀM XỬ LÝ ÂM THANH & CÒI BUZZER (Mục 3.1.1)
// ==========================================
// Điều khiển còi bằng xung vuông 1 kHz trong 300 ms
void beep(unsigned int durationMs = 300) {
  unsigned long start = millis();
  while (millis() - start < durationMs) {
    digitalWrite(BUZ_PIN, HIGH);
    delayMicroseconds(500);
    digitalWrite(BUZ_PIN, LOW);
    delayMicroseconds(500);
  }
}

// Cập nhật bộ lọc Moving Average (Mục 3.1.3)
float updateMovingAverage(int newRssi) {
  rssiSamples[sampleHead] = newRssi;
  sampleHead = (sampleHead + 1) % WINDOW;
  if (sampleCount < WINDOW) sampleCount++;

  long sum = 0;
  for (int i = 0; i < sampleCount; i++) {
    sum += rssiSamples[i];
  }
  return (float)sum / (float)sampleCount;
}

// Reset bộ lọc khi mất hẳn tín hiệu
void resetMovingAverage() {
  sampleHead = 0;
  sampleCount = 0;
}

// ==========================================
// 7. GIAO TIẾP MQTT & XỬ LÝ LỆNH ĐIỀU KHIỂN
// ==========================================
bool guiStatus(const char* payload, bool retain = false) {
  if (mqttClient.connected()) {
    bool ok = mqttClient.publish(TOPIC_STATUS, payload, retain);
    if (ok) {
      Serial.printf("[MQTT] Gửi %s: %s\n", TOPIC_STATUS, payload);
    }
    return ok;
  }
  return false;
}

// Xử lý khi nhận được bản tin lệnh (Mục 3.2.3, Hình 3.13)
void onMessage(char* topic, byte* payload, unsigned int length) {
  char message[256];
  if (length >= sizeof(message)) length = sizeof(message) - 1;
  memcpy(message, payload, length);
  message[length] = '\0';

  Serial.printf("[MQTT] Nhận %s: %s\n", topic, message);

  // Đọc lệnh bằng ArduinoJson
  JsonDocument doc;
  deserializeJson(doc, message);
  const char* cmd = doc["cmd"] | "";

  // Dự phòng nếu chuỗi không phải chuẩn json thuần
  if (strlen(cmd) == 0) {
    if (strstr(message, "buzzer_on")) cmd = "buzzer_on";
    else if (strstr(message, "buzzer_off")) cmd = "buzzer_off";
    else if (strstr(message, "hang") || strstr(message, "test_wdt")) cmd = "hang";
  }

  char ackBuf[160];
  unsigned long uptime_s = millis() / 1000;

  if (strcmp(cmd, "buzzer_on") == 0) {
    forceAlarmOn = true;
    forceAlarmOff = false;
    digitalWrite(LED_PIN, HIGH);
    beep(300);

    snprintf(ackBuf, sizeof(ackBuf),
             "{\"type\":\"ack\",\"cmd\":\"%s\",\"result\":\"ok\",\"uptime_s\":%lu}",
             cmd, uptime_s);
    guiStatus(ackBuf, false);
  } else if (strcmp(cmd, "buzzer_off") == 0) {
    forceAlarmOff = true;
    forceAlarmOn = false;
    digitalWrite(LED_PIN, LOW);

    snprintf(ackBuf, sizeof(ackBuf),
             "{\"type\":\"ack\",\"cmd\":\"%s\",\"result\":\"ok\",\"uptime_s\":%lu}",
             cmd, uptime_s);
    guiStatus(ackBuf, false);
  } else if (strcmp(cmd, "hang") == 0 || strcmp(cmd, "test_wdt") == 0) {
    // Kịch bản kiểm thử Watchdog Timer: Giả lập treo CPU để WDT tự động phục hồi sau 10s
    Serial.println("[WDT TEST] Kích hoạt giả lập treo chip (vòng lặp vô tận)! WDT sẽ tự reset sau 10 giây...");
    snprintf(ackBuf, sizeof(ackBuf),
             "{\"type\":\"ack\",\"cmd\":\"%s\",\"result\":\"wdt_testing_reboot_in_10s\",\"uptime_s\":%lu}",
             cmd, uptime_s);
    guiStatus(ackBuf, false);
    delay(200);
    while (1) {
      // Vòng lặp vô tận chặn hoàn toàn loop() và không reset WDT
      // Sau 10 giây, phần cứng Watchdog Timer của ESP32 sẽ buộc Panic & Reset vi điều khiển!
    }
  } else {
    snprintf(ackBuf, sizeof(ackBuf),
             "{\"type\":\"ack\",\"cmd\":\"%s\",\"result\":\"error\",\"uptime_s\":%lu}",
             cmd, uptime_s);
    guiStatus(ackBuf, false);
  }
}

// ==========================================
// 8. CƠ CHẾ DUY TRÌ MẠNG TỰ ĐỘNG (Hình 3.8 & Mục 3.2.3)
// ==========================================
void duyTriMang() {
  unsigned long now = millis();

  // 1) Wi-Fi
  if (WiFi.status() != WL_CONNECTED) {
    if (wifiTungOK) {
      Serial.println("[Wi-Fi] Mất kết nối");
      wifiTungOK = false;
      daThuWifi = false;
      choWifi = WIFI_RETRY_MIN;
      solanWifi = 0;
      wifiClient.stop();
    }
    if (now < chanWifiDen) return; // Đang mô phỏng mất mạng Wi-Fi

    if (!daThuWifi || (now - lanThuWifi >= choWifi)) {
      if (solanWifi > 0) {
        choWifi = (choWifi * 2 > WIFI_RETRY_MAX) ? WIFI_RETRY_MAX : choWifi * 2;
      }
      daThuWifi = true;
      lanThuWifi = now;
      solanWifi++;

      if (solanWifi == 1 && !daKetNoiLanDau) {
        Serial.println("[Wi-Fi] Đang kết nối...");
      } else {
        Serial.printf("[Wi-Fi] Đang kết nối lại (lần %d)...\n", solanWifi);
        WiFi.disconnect();
        delay(100);
      }
      WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
    }
    return;
  }

  if (!wifiTungOK) {
    wifiTungOK = true;
    daKetNoiLanDau = true;
    Serial.printf("[Wi-Fi] Đã kết nối, IP=%s\n", WiFi.localIP().toString().c_str());
  }

  // 2) MQTT
  if (!mqttClient.connected()) {
    if (mqttTungOK) {
      Serial.println("[MQTT] Mất kết nối với broker");
      mqttTungOK = false;
      daThuMqtt = false;
      choMqtt = MQTT_RETRY_MIN;
      solanMqtt = 0;
    }
    if (now < chanMqttDen) return; // Đang mô phỏng mất kết nối MQTT

    if (!daThuMqtt || (now - lanThuMqtt >= choMqtt)) {
      if (solanMqtt > 0) {
        choMqtt = (choMqtt * 2 > MQTT_RETRY_MAX) ? MQTT_RETRY_MAX : choMqtt * 2;
      }
      daThuMqtt = true;
      lanThuMqtt = now;
      solanMqtt++;

      Serial.printf("[MQTT] Đang kết nối %s:%d (lần %d)...\n", MQTT_HOST, MQTT_PORT, solanMqtt);
      const char* will = "{\"type\":\"device\",\"state\":\"offline\"}";

      if (mqttClient.connect(clientId, NULL, NULL, TOPIC_STATUS, 1, true, will)) {
        Serial.printf("[MQTT] Đã kết nối (clientId=%s)\n", clientId);
        mqttClient.subscribe(TOPIC_CMD, 1);
        Serial.printf("[MQTT] Đã đăng ký nhận %s\n", TOPIC_CMD);

        char js[128];
        snprintf(js, sizeof(js), "{\"type\":\"device\",\"state\":\"online\",\"client\":\"%s\"}", clientId);
        mqttTungOK = true;

        if (mocTuDong == 0) mocTuDong = millis();
        guiStatus(js, true); // retained message
      } else {
        Serial.printf("[MQTT] Kết nối thất bại (mã lỗi %d), thử lại sau %lu giây\n",
                      mqttClient.state(), choMqtt / 1000);
      }
    }
  }
}

// ==========================================
// 9. KỊCH BẢN GIẢ LẬP RỚT MẠNG TỰ ĐỘNG & NÚT BẤM (Mục 3.2.3)
// ==========================================
void xuLyGiaLapMang() {
  unsigned long now = millis();

  // Kiểm tra nút bấm mô phỏng rớt mạng (Bảng 3.9)
  if (digitalRead(BTN_WIFI_PIN) == LOW && now >= chanWifiDen) {
    chanWifiDen = now + WIFI_DROP_MS;
    WiFi.disconnect();
    Serial.printf("[NÚT NHẤN] Giả lập rớt Wi-Fi trong %lu giây\n", WIFI_DROP_MS / 1000);
  }

  if (digitalRead(BTN_MQTT_PIN) == LOW && now >= chanMqttDen) {
    chanMqttDen = now + MQTT_DROP_MS;
    wifiClient.stop();
    Serial.printf("[NÚT NHẤN] Giả lập rớt kết nối MQTT trong %lu giây\n", MQTT_DROP_MS / 1000);
  }

#if MANUAL_DEMO_MODE
  // Nút bật/tắt chế độ RSSI yếu (-90 dBm)
  int btnWeak = digitalRead(BTN_WEAK_PIN);
  if (btnWeak == LOW && lastBtnWeakState == HIGH && (now - lastBtnWeakTime > 250)) {
    lastBtnWeakTime = now;
    manualWeakMode = !manualWeakMode;
    if (manualWeakMode) manualLostMode = false;
    Serial.printf("[NÚT NHẤN] Chế độ RSSI yếu (-90 dBm): %s\n", manualWeakMode ? "BẬT" : "TẮT (Về gần)");
  }
  lastBtnWeakState = btnWeak;

  // Nút bật/tắt chế độ Mất tín hiệu BLE
  int btnLost = digitalRead(BTN_LOST_PIN);
  if (btnLost == LOW && lastBtnLostState == HIGH && (now - lastBtnLostTime > 250)) {
    lastBtnLostTime = now;
    manualLostMode = !manualLostMode;
    if (manualLostMode) manualWeakMode = false;
    Serial.printf("[NÚT NHẤN] Chế độ Mất sóng BLE: %s\n", manualLostMode ? "BẬT" : "TẮT (Có sóng lại)");
  }
  lastBtnLostState = btnLost;
#else
  // Kịch bản rớt mạng tự động theo chu kỳ 120s (Bảng 3.10 & 3.11)
  if (mocTuDong > 0) {
    unsigned long chuKyHienTai = (now - mocTuDong) / AUTO_CYCLE_MS;
    unsigned long thoiGianTrongChuKy = (now - mocTuDong) % AUTO_CYCLE_MS;

    if (chuKyHienTai != chuKyTuDongHienTai) {
      chuKyTuDongHienTai = chuKyHienTai;
      daRotWifiTuDong = false;
      daRotMqttTuDong = false;
    }

    // Giây 30: Tự ngắt Wi-Fi 10 giây
    if (!daRotWifiTuDong && thoiGianTrongChuKy >= AUTO_WIFI_DROP_AT) {
      daRotWifiTuDong = true;
      chanWifiDen = now + WIFI_DROP_MS;
      WiFi.disconnect();
      Serial.printf("[MÔ PHỎNG TỰ ĐỘNG] Rớt Wi-Fi trong %lu giây\n", WIFI_DROP_MS / 1000);
    }

    // Giây 80: Tự ngắt MQTT 6 giây
    if (!daRotMqttTuDong && thoiGianTrongChuKy >= AUTO_MQTT_DROP_AT) {
      daRotMqttTuDong = true;
      chanMqttDen = now + MQTT_DROP_MS;
      wifiClient.stop();
      Serial.printf("[MÔ PHỎNG TỰ ĐỘNG] Rớt kết nối MQTT trong %lu giây\n", MQTT_DROP_MS / 1000);
    }
  }
#endif
}

// ==========================================
// 10. KỊCH BẢN MÔ PHỎNG BEACON (THỦ CÔNG HOẶC CHU KỲ 80 GIÂY)
// ==========================================
bool moPhongBeacon(int &rssiOut) {
#if MANUAL_DEMO_MODE
  if (manualLostMode) {
    return false;
  }
  int baseRssi = manualWeakMode ? -90 : -60;
  int noise = random(-3, 4);
  rssiOut = baseRssi + noise;
  return true;
#else
  unsigned long uptime_s = millis() / 1000;
  int secInCycle = uptime_s % 80;
  int baseRssi = -60;
  bool coGoi = true;

  if (secInCycle < 15) {
    // Giai đoạn A: 0 - 15s (Thẻ ở gần)
    baseRssi = -60;
  } else if (secInCycle < 30) {
    // Giai đoạn B: 15 - 30s (Thẻ ra xa dần, -2 dBm mỗi giây)
    baseRssi = -60 - (secInCycle - 15) * 2;
  } else if (secInCycle < 45) {
    // Giai đoạn C: 30 - 45s (Thẻ ở xa, quá ngưỡng)
    baseRssi = -90;
  } else if (secInCycle < 60) {
    // Giai đoạn D: 45 - 60s (Thẻ quay lại gần)
    baseRssi = -62;
  } else if (secInCycle < 70) {
    // Giai đoạn E: 60 - 70s (Mất tín hiệu)
    coGoi = false;
  } else {
    // Giai đoạn F: 70 - 80s (Thẻ xuất hiện trở lại)
    baseRssi = -62;
  }

  if (coGoi) {
    // Cộng thêm nhiễu ngẫu nhiên từ -3 đến +3 dBm
    int noise = random(-3, 4);
    rssiOut = baseRssi + noise;
  }

  return coGoi;
#endif
}

// ==========================================
// 11. GIẢI MÃ GÓI QUẢNG CÁO IBEACON (Bảng 3.3 & Mục 3.1.3)
// ==========================================
bool giaiMaGoi(const uint8_t* payload, size_t len, char* outUuid, uint16_t &outMajor, uint16_t &outMinor, int8_t &outTxPower) {
  // Gói iBeacon chuẩn dài 25 byte
  // 4 byte đầu: 0x4C, 0x00, 0x02, 0x15
  if (len < 25) return false;
  if (payload[0] != 0x4C || payload[1] != 0x00 || payload[2] != 0x02 || payload[3] != 0x15) {
    return false;
  }

  // UUID 16 byte từ byte 4 đến 19
  sprintf(outUuid,
          "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
          payload[4], payload[5], payload[6], payload[7],
          payload[8], payload[9], payload[10], payload[11],
          payload[12], payload[13], payload[14], payload[15],
          payload[16], payload[17], payload[18], payload[19]);

  // Major: byte 20-21 (big-endian)
  outMajor = (payload[20] << 8) | payload[21];
  // Minor: byte 22-23 (big-endian)
  outMinor = (payload[22] << 8) | payload[23];
  // TxPower: byte 24 (signed int8)
  outTxPower = (int8_t)payload[24];

  return true;
}

// ==========================================
// 12. QUY TRÌNH CHU KỲ ĐỌC VÀ BÁO CÁO (Lưu đồ Hình 3.2)
// ==========================================
void xuLyChuKy1Giay() {
  unsigned long now = millis();
  unsigned long uptime_s = now / 1000;

  int rawRssi = 0;
  bool coGoi = false;

#if USE_REAL_BLE
  // Trong chế độ mạch thật, trạng thái có gói và RSSI được cập nhật từ BLE Scan
  coGoi = (now - lastPacketTime <= 1500);
#else
  // Chế độ mô phỏng Wokwi đồng bộ kịch bản 80s
  coGoi = moPhongBeacon(rawRssi);
#endif

  if (coGoi) {
    lastPacketTime = now;
    float rssi_tb = updateMovingAverage(rawRssi);

    // Xét ngưỡng báo động theo hysteresis (-85 dBm và -82 dBm)
    const char* subState = "in_range";
    const char* displayState = "TRONG PHẠM VI";

    if (rssi_tb < (float)RSSI_THRESHOLD) {
      if (weakStartTime == 0) weakStartTime = now;
      if (now - weakStartTime >= ALARM_DELAY_MS) {
        alarmActive = true;
        subState = "weak";
        displayState = "BÁO ĐỘNG";
      } else {
        subState = "in_range";
        displayState = "RSSI YẾU";
      }
    } else if (rssi_tb >= (float)RSSI_CLEAR) {
      weakStartTime = 0;
      alarmActive = false;
      forceAlarmOff = false; // Reset chế độ tắt cưỡng bức khi sóng đã mạnh trở lại
      subState = "in_range";
      displayState = "TRONG PHẠM VI";
    } else {
      // Khoảng trễ hysteresis giữa -85 và -82: giữ nguyên alarmActive
      if (alarmActive) {
        subState = "weak";
        displayState = "BÁO ĐỘNG";
      } else {
        subState = "in_range";
        displayState = (weakStartTime > 0) ? "RSSI YẾU" : "TRONG PHẠM VI";
      }
    }

    // In ra Serial Monitor đúng chuẩn đồ án (Hình 3.3, 3.4, 3.5, 3.9)
    if (alarmActive && strcmp(displayState, "BÁO ĐỘNG") == 0) {
      Serial.printf("[%3lu s] MAC=%s UUID=%s Major=%d Minor=%d TxPower=%d RSSI=%d dBm TB=%.1f dBm | %s\n",
                    uptime_s, TARGET_MAC, TARGET_UUID, TARGET_MAJOR, TARGET_MINOR, TARGET_TXPOWER,
                    rawRssi, rssi_tb, displayState);
    } else if (strcmp(displayState, "RSSI YẾU") == 0) {
      Serial.printf("[%3lu s] MAC=%s UUID=%s Major=%d Minor=%d TxPower=%d RSSI=%d dBm TB=%.1f dBm | %s\n",
                    uptime_s, TARGET_MAC, TARGET_UUID, TARGET_MAJOR, TARGET_MINOR, TARGET_TXPOWER,
                    rawRssi, rssi_tb, displayState);
    } else {
      Serial.printf("[%3lu s] MAC=%s UUID=%s Major=%d Minor=%d TxPower=%d RSSI=%d dBm TB=%.1f dBm | %s\n",
                    uptime_s, TARGET_MAC, TARGET_UUID, TARGET_MAJOR, TARGET_MINOR, TARGET_TXPOWER,
                    rawRssi, rssi_tb, displayState);
    }

    // Gửi bản tin trạng thái MQTT (Bảng 3.8)
    char js[280];
    snprintf(js, sizeof(js),
             "{\"type\":\"rssi\",\"mac\":\"%s\",\"uuid\":\"%s\",\"major\":%d,\"minor\":%d,\"txpower\":%d,\"rssi\":%d,\"rssi_tb\":%.1f,\"state\":\"%s\",\"alarm\":%s,\"uptime_s\":%lu}",
             TARGET_MAC, TARGET_UUID, TARGET_MAJOR, TARGET_MINOR, TARGET_TXPOWER,
             rawRssi, rssi_tb, subState, alarmActive ? "true" : "false", uptime_s);
    guiStatus(js, false);

  } else {
    // Không có gói tin mới: tính thời gian vắng mặt (gap)
    unsigned long gap_s = (now - lastPacketTime) / 1000;

    if (gap_s >= (LOST_TIMEOUT_MS / 1000)) {
      // Mất tín hiệu quá 5s -> Kích hoạt báo động mất cắp (Hình 3.6)
      alarmActive = true;
      resetMovingAverage();
      weakStartTime = 0;

      Serial.printf("[%3lu s] MAC=%s | MẤT TÍN HIỆU %lu s | BÁO ĐỘNG\n",
                    uptime_s, TARGET_MAC, gap_s);

      char js[200];
      snprintf(js, sizeof(js),
               "{\"type\":\"rssi\",\"mac\":\"%s\",\"state\":\"lost\",\"gap_s\":%lu,\"alarm\":true,\"uptime_s\":%lu}",
               TARGET_MAC, gap_s, uptime_s);
      guiStatus(js, false);

    } else if (gap_s >= 2) {
      // Chưa đủ 5s (từ 2s đến dưới 5s) -> Chờ tín hiệu, chưa báo động (Hình 3.6)
      Serial.printf("[%3lu s] MAC=%s | Không có gói mới %lu s | Chờ tín hiệu\n",
                    uptime_s, TARGET_MAC, gap_s);

      char js[200];
      snprintf(js, sizeof(js),
               "{\"type\":\"rssi\",\"mac\":\"%s\",\"state\":\"waiting\",\"gap_s\":%lu,\"alarm\":false,\"uptime_s\":%lu}",
               TARGET_MAC, gap_s, uptime_s);
      guiStatus(js, false);
    }
  }

  // Quyết định trạng thái chấp hành của Còi & LED tại chỗ
  bool thucThiAlarm = (alarmActive || forceAlarmOn) && (!forceAlarmOff);
  if (thucThiAlarm) {
    digitalWrite(LED_PIN, HIGH);
    beep(300); // Còi kêu 300 ms trong mỗi chu kỳ 1 giây
  } else {
    digitalWrite(LED_PIN, LOW);
  }
}

// ==========================================
// 13. KHỞI TẠO HỆ THỐNG (setup)
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(200);

  // In tiêu đề khởi động khớp báo cáo (Hình 3.9)
  Serial.println("== ESP32 quét BLE Beacon + MQTT (mô phỏng) ==");

  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZ_PIN, OUTPUT);
  pinMode(BTN_WIFI_PIN, INPUT_PULLUP);
  pinMode(BTN_MQTT_PIN, INPUT_PULLUP);
  pinMode(BTN_WEAK_PIN, INPUT_PULLUP);
  pinMode(BTN_LOST_PIN, INPUT_PULLUP);

  digitalWrite(LED_PIN, LOW);
  digitalWrite(BUZ_PIN, LOW);

  // Tạo ngẫu nhiên Client ID: esp32-nhom14-xxxx (Bảng 3.6)
  uint16_t randId = (uint16_t)esp_random();
  snprintf(clientId, sizeof(clientId), "esp32-nhom14-%04x", randId);

  // Cấu hình MQTT Client (Bảng 3.6)
  mqttClient.setServer(MQTT_HOST, MQTT_PORT);
  mqttClient.setCallback(onMessage);
  mqttClient.setKeepAlive(15);
  mqttClient.setSocketTimeout(4);
  mqttClient.setBufferSize(512);

#if USE_REAL_BLE
  BLEDevice::init("");
  BLEScan* pBLEScan = BLEDevice::getScan();
  pBLEScan->setActiveScan(true);
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);
#endif

  // 2. KHỞI TẠO TASK WATCHDOG TIMER (WDT) Ở CUỐI SETUP
  // Đảm bảo tương thích linh hoạt giữa cả ESP-IDF v4 (Arduino 2.x) và ESP-IDF v5 (Arduino 3.x)
  Serial.printf("[WDT] Khởi tạo Watchdog Timer (%d giây)...\n", WDT_TIMEOUT);
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t wdt_config = {
    .timeout_ms = WDT_TIMEOUT * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true // Tự động reset chip và xuất panic log nếu treo
  };
  esp_task_wdt_init(&wdt_config);
#else
  esp_task_wdt_init(WDT_TIMEOUT, true);
#endif
  esp_task_wdt_add(NULL); // Đăng ký theo dõi task chính (loop task)
}

// ==========================================
// 14. VÒNG LẶP CHÍNH (loop)
// ==========================================
void loop() {
  // 1. Duy trì kết nối mạng Non-blocking
  duyTriMang();

  // 2. Lắng nghe bản tin MQTT đến
  if (mqttClient.connected()) {
    mqttClient.loop();
  }

  // 3. Xử lý các kịch bản rớt mạng (Tự động hoặc Nút nhấn)
  xuLyGiaLapMang();

  // 4. Chu kỳ xử lý định thời 1 giây
  unsigned long now = millis();
  if (now - lastPeriodTime >= PERIOD_MS) {
    lastPeriodTime = now;
    xuLyChuKy1Giay();
  }

  // 5. RESET WATCHDOG TIMER (FEED THE DOG)
  // Báo cho phần cứng vi điều khiển biết vòng lặp vẫn đang hoạt động thông suốt
  esp_task_wdt_reset();

  delay(10); // Nhường chu kỳ CPU
}
