// SENDER CODE (ESP32-S3) - ESP-NOW + HTTP POST to Backend (/predict)
#include <Arduino.h>
#include <Wire.h>
#include <esp_wifi.h>
#include <esp_wifi_types.h>
#include <esp_now.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Adafruit_ADS1X15.h>
#include <QMI8658.h>
#include <math.h>
#include <ArduinoJson.h>

// ──── PIN DEFINITIONS ───────────────────────────────────────────────────────────
#ifndef SENSOR_SCL
#define SENSOR_SCL  14
#endif
#ifndef SENSOR_SDA
#define SENSOR_SDA  15
#endif
#ifndef SENSOR_IRQ
#define SENSOR_IRQ  4
#endif

// ──── PERIPHERAL ADDRESSES & CONSTANTS ─────────────────────────────────────────
const uint8_t ADS1015_1_ADDRESS = 0x48;
const uint8_t ADS1015_2_ADDRESS = 0x49;
const int NUM_FLEX_SENSORS = 5;
const int CALIBRATION_SAMPLES = 1000;
#define SLAVE_TIMEOUT_MS 2000

// ──── Wi-Fi & BACKEND CONFIG ───────────────────────────────────────────────────
static const char* STA_SSID = "HONOR200";
static const char* STA_PASS = "87654321";
#define BACKEND_URL "http://10.143.137.7:8000/predict"
#define USE_INSECURE_TLS 1

// ──── OBJECTS ──────────────────────────────────────────────────────────────────
Adafruit_ADS1015 ads1015_1;
Adafruit_ADS1015 ads1015_2;
QMI8658          imu;

// ──── CALIB & FILTER ───────────────────────────────────────────────────────────
float mean_acd_max[NUM_FLEX_SENSORS] = {1800,1800,1800,1800,1800};
float mean_acd_low[NUM_FLEX_SENSORS]  = {900,900,900,900,900};
float low_value = 0.0f, high_value = 1000.0f;
float flex_raw_value[NUM_FLEX_SENSORS];
unsigned long start_timestamp = 0;

static const float alpha = 0.5f;
float filtered_ax=0, filtered_ay=0, filtered_az=0;
float filtered_ax_slav=0, filtered_ay_slav=0, filtered_az_slav=0;


// ──── DATA STRUCT ──────────────────────────────────────────────────────────────
struct SensorData {
  float ax_slav=0, ay_slav=0, az_slav=0, gx_slav=0, gy_slav=0, gz_slav=0;
  float angle_x_slav=0, angle_y_slav=0, angle_z_slav=0;
  float flex_slav[NUM_FLEX_SENSORS] = {0,0,0,0,0};
  float ax=0, ay=0, az=0, gx=0, gy=0, gz=0;
  float angle_x=0, angle_y=0, angle_z=0;
  float flex[NUM_FLEX_SENSORS] = {0,0,0,0,0};
  volatile bool slav_online = false;
};
SensorData MyData;

// ──── ESP-NOW ──────────────────────────────────────────────────────────────────
uint8_t slaveAddress[] = {0xFC, 0x01, 0x2C, 0xD9, 0x35, 0x9C}; // ปรับให้ตรงอุปกรณ์
unsigned long last_slave_message_time = 0;

// ──── FEATURE WINDOW (สะสมข้อมูลล่าสุด) ───────────────────────────────────────
static const uint32_t SAMPLE_PERIOD_MS  = 50;     // delay(50) ≈ 20Hz
static const uint32_t TARGET_WINDOW_MS  = 5000;   // ขนาดหน้าต่างสูงสุด ~5s
static const int      WIN_ROWS          = 160;    // 160*50ms ≈ 8s (เผื่อบัฟเฟอร์)
static const int      WIN_FEATS         = 28;
// เริ่มส่งเมื่อมีข้อมูลพอสำหรับโมเดล (อย่างน้อย 48 แถว = 48x28 → ย่อเป็น 48x28 ที่ฝั่งเซิร์ฟเวอร์)
static const int      MIN_ROWS_TO_SEND  = 48;

float         winBuf[WIN_ROWS][WIN_FEATS];
unsigned long winTs [WIN_ROWS];                   // จะไม่ใช้เลือกหน้าต่างแล้ว แต่คงไว้ได้
int           winIndex = 0;
bool          winFilled = false;

unsigned long lastHttpPost = 0;
const uint32_t HTTP_POST_INTERVAL_MS = 1000;      // โพสต์ทุก ~1s

// ──── PROTOTYPES ───────────────────────────────────────────────────────────────
void OnMessageReceived(const esp_now_recv_info* info, const uint8_t* incomingData, int len);
void OnDataSent(const wifi_tx_info_t* tx_info, esp_now_send_status_t status);

void readAllFlexSensors(float* raw_values);
void flexCalibration();
void ADS1015_INITIALIZATION();
void QMI8658_INITIALIZATION();
void resetCsvTimestamp();
void printCountdown(int seconds, const char* message_prefix = "[Arduino]");
void connectWiFiSTA();
void InitEspNow();
void RegisterPeer();
void SendCommand(int command_code);

bool postToBackend(const String& jsonPayload, String& responseOut);
void buildOneFeatureRow(float outRow[WIN_FEATS]);
void buildJsonPayloadLast5s(String& out);

// ──── ESP-NOW CALLBACKS ────────────────────────────────────────────────────────
void OnDataSent(const wifi_tx_info_t* tx_info, esp_now_send_status_t status) {
  if (status != ESP_NOW_SEND_SUCCESS) Serial.println("[Imotan Joe] Command delivery failed");
}

void RegisterPeer() {
  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, slaveAddress, 6);
  peerInfo.encrypt = false;
  peerInfo.ifidx = WIFI_IF_STA;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) Serial.println("Failed to add peer");
}

void OnMessageReceived(const esp_now_recv_info* info, const uint8_t* incomingData, int len) {
  StaticJsonDocument<512> doc;
  if (deserializeJson(doc, incomingData, len) != DeserializationError::Ok) return;

  if (doc.containsKey("ax")) {
    MyData.ax_slav = doc["ax"]; MyData.ay_slav = doc["ay"]; MyData.az_slav = doc["az"];
    MyData.gx_slav = doc["gx"]; MyData.gy_slav = doc["gy"]; MyData.gz_slav = doc["gz"];
    for (int i=0;i<NUM_FLEX_SENSORS;i++) {
      String key = "flex_" + String(i);
      MyData.flex_slav[i] = doc[key];
    }
    if ((int)doc["slav_online"] == 1) {
      if (!MyData.slav_online) Serial.println("\n[Imotan Joe] Warboy connected! Data logging started.");
      MyData.slav_online = true;
      last_slave_message_time = millis();
    }
  }
}

void InitEspNow() {
  if (esp_now_init() != ESP_OK) { Serial.println("Error initializing ESP-NOW"); return; }
  esp_now_register_recv_cb(OnMessageReceived);
  esp_now_register_send_cb(OnDataSent);
  RegisterPeer();
}

void SendCommand(int command_code) {
  StaticJsonDocument<64> doc; doc["imotan_command"] = command_code;
  String msg; serializeJson(doc, msg);
  esp_now_send(slaveAddress, (uint8_t*)msg.c_str(), msg.length());
}

// ──── SETUP ────────────────────────────────────────────────────────────────────
void setup() {
  Wire.begin(SENSOR_SDA, SENSOR_SCL);
  Serial.begin(115200);
  unsigned long t0 = millis(); while (!Serial && millis() - t0 < 3000) { delay(10); }

  Serial.println("\n[BOOT] Master starting...");
  ADS1015_INITIALIZATION();
  QMI8658_INITIALIZATION();

  WiFi.mode(WIFI_STA);
  connectWiFiSTA();
  InitEspNow();

  resetCsvTimestamp();
  Serial.printf("[MASTER] STA MAC = %s\n", WiFi.macAddress().c_str());
  Serial.println("[Imotan Joe] Waiting for Warboy...");
}

// ──── LOOP ─────────────────────────────────────────────────────────────────────
void loop() {
  if (WiFi.status() != WL_CONNECTED) connectWiFiSTA();

  if (MyData.slav_online && (millis() - last_slave_message_time > SLAVE_TIMEOUT_MS)) {
    MyData.slav_online = false;
    Serial.println("\n[Imotan Joe] Warboy connection lost (timeout).");
  }

  if (MyData.slav_online) {
    // อ่าน flex (master)
    readAllFlexSensors(flex_raw_value);
    for (int i = 0; i < NUM_FLEX_SENSORS; i++) {
      if (mean_acd_max[i] != mean_acd_low[i]) {
        MyData.flex[i] = ((flex_raw_value[i] - mean_acd_low[i]) *
                          (high_value - low_value) /
                          (mean_acd_max[i] - mean_acd_low[i])) + low_value;
      } else MyData.flex[i] = low_value;
      MyData.flex[i] = constrain(MyData.flex[i], low_value, high_value);
    }

    // อ่าน IMU (master)
    QMI8658_Data d;
    if (imu.readSensorData(d)) {
      MyData.ax = d.accelX; MyData.ay = d.accelY; MyData.az = d.accelZ;
      MyData.gx = d.gyroX;  MyData.gy = d.gyroY;  MyData.gz = d.gyroZ;
    }

    // Low-pass
    filtered_ax      = alpha * MyData.ax      + (1.0f - alpha) * filtered_ax;
    filtered_ay      = alpha * MyData.ay      + (1.0f - alpha) * filtered_ay;
    filtered_az      = alpha * MyData.az      + (1.0f - alpha) * filtered_az;
    filtered_ax_slav = alpha * MyData.ax_slav + (1.0f - alpha) * filtered_ax_slav;
    filtered_ay_slav = alpha * MyData.ay_slav + (1.0f - alpha) * filtered_ay_slav;
    filtered_az_slav = alpha * MyData.az_slav + (1.0f - alpha) * filtered_az_slav;

    MyData.angle_x      = atan2f(filtered_ay,      sqrtf(filtered_ax*filtered_ax + filtered_az*filtered_az)) * RAD_TO_DEG;
    MyData.angle_y      = atan2f(filtered_ax,      sqrtf(filtered_ay*filtered_ay + filtered_az*filtered_az)) * RAD_TO_DEG;
    MyData.angle_z      = atan2f(sqrtf(filtered_ax*filtered_ax + filtered_ay*filtered_ay), filtered_az) * RAD_TO_DEG;
    MyData.angle_x_slav = atan2f(filtered_ay_slav, sqrtf(filtered_ax_slav*filtered_ax_slav + filtered_az_slav*filtered_az_slav)) * RAD_TO_DEG;
    MyData.angle_y_slav = atan2f(filtered_ax_slav, sqrtf(filtered_ay_slav*filtered_ay_slav + filtered_az_slav*filtered_az_slav)) * RAD_TO_DEG;
    MyData.angle_z_slav = atan2f(sqrtf(filtered_ax_slav*filtered_ax_slav + filtered_ay_slav*filtered_ay_slav), filtered_az_slav) * RAD_TO_DEG;

    // เติมหนึ่งแถวลงบัฟเฟอร์ + timestamp (timestamp คงไว้ แต่ไม่ได้ใช้เลือกช่วงแล้ว)
    float row[WIN_FEATS];
    buildOneFeatureRow(row);
    for (int j=0; j<WIN_FEATS; ++j) winBuf[winIndex][j] = row[j];
    winTs[winIndex] = millis();
    winIndex++; if (winIndex >= WIN_ROWS) { winIndex = 0; winFilled = true; }

    // ส่งทุก ~1s โดยหยิบช่วง "ล่าสุด" ไม่เกิน 5s — เริ่มส่งเมื่อมี ≥ 48 แถว
    if (millis() - lastHttpPost >= HTTP_POST_INTERVAL_MS) {
      lastHttpPost = millis();

      String json;
      buildJsonPayloadLast5s(json);

      if (json.length() == 0) {
        int cap = winFilled ? WIN_ROWS : winIndex;
        Serial.printf("[JSON] waiting: have %d rows, need >= %d (≈%.1fs)\n",
                      cap, MIN_ROWS_TO_SEND,
                      MIN_ROWS_TO_SEND * (SAMPLE_PERIOD_MS / 1000.0f));
        delay(SAMPLE_PERIOD_MS);
        return;
      }

      Serial.println("[JSON-PAYLOAD]");
      Serial.println(json);
      Serial.printf("[JSON] size=%u bytes\n", (unsigned)json.length());

      String resp;
      if (postToBackend(json, resp)) {
        Serial.print("[PREDICT] "); Serial.println(resp);
      }
    }

    delay(SAMPLE_PERIOD_MS);
  } else {
    delay(500);
  }
}

// ──── Wi-Fi HELPERS ────────────────────────────────────────────────────────────
void connectWiFiSTA() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.printf("[WiFi] Connecting to %s ...\n", STA_SSID);
  WiFi.begin(STA_SSID, STA_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(300); Serial.print("."); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WiFi] Connected. IP: %s\n", WiFi.localIP().toString().c_str());
    uint8_t primary = 0; wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&primary, &second) == ESP_OK) {
      Serial.printf("[WiFi] Channel: %u (secondary=%d)\n", primary, (int)second);
    }
  } else {
    Serial.println("[WiFi] Failed (timeout). Will retry in loop.");
  }
}

// ──── HTTP HELPERS ────────────────────────────────────────────────────────────
bool postToBackend(const String& jsonPayload, String& responseOut) {
  HTTPClient http;
  String url = BACKEND_URL;

  if (url.startsWith("https://")) {
    WiFiClientSecure client;
    #if USE_INSECURE_TLS
      client.setInsecure();
    #endif
    if (!http.begin(client, url)) { Serial.println("[HTTP] begin (HTTPS) failed"); return false; }
  } else {
    WiFiClient client;
    if (!http.begin(client, url)) { Serial.println("[HTTP] begin (HTTP) failed"); return false; }
  }

  http.setTimeout(3000); // กันค้างเล็กน้อย
  http.addHeader("Content-Type", "application/json");
  int code = http.POST((uint8_t*)jsonPayload.c_str(), jsonPayload.length());
  if (code > 0 && code / 100 == 2) {
    responseOut = http.getString();
    http.end();
    return true;
  } else {
    Serial.printf("[HTTP] POST failed: code=%d err=%s\n", code, http.errorToString(code).c_str());
  }
  http.end();
  return false;
}

// ──── FEATURE MAPPING (28 ช่อง/แถว) ───────────────────────────────────────────
void buildOneFeatureRow(float outRow[WIN_FEATS]) {
  int k = 0;
  for (int i=0;i<NUM_FLEX_SENSORS && k<WIN_FEATS; ++i) outRow[k++] = MyData.flex[i];

  if (k+6 <= WIN_FEATS) {
    outRow[k++] = filtered_ax; outRow[k++] = filtered_ay; outRow[k++] = filtered_az;
    outRow[k++] = MyData.gx;   outRow[k++] = MyData.gy;   outRow[k++] = MyData.gz;
  }

  for (int i=0;i<NUM_FLEX_SENSORS && k<WIN_FEATS; ++i) outRow[k++] = MyData.flex_slav[i];

  if (k+6 <= WIN_FEATS) {
    outRow[k++] = filtered_ax_slav; outRow[k++] = filtered_ay_slav; outRow[k++] = filtered_az_slav;
    outRow[k++] = MyData.gx_slav;   outRow[k++] = MyData.gy_slav;   outRow[k++] = MyData.gz_slav;
  }

  if (k+6 <= WIN_FEATS) {
    outRow[k++] = MyData.angle_x; outRow[k++] = MyData.angle_y; outRow[k++] = MyData.angle_z;
    outRow[k++] = MyData.angle_x_slav; outRow[k++] = MyData.angle_y_slav; outRow[k++] = MyData.angle_z_slav;
  }

  while (k < WIN_FEATS) outRow[k++] = 0.0f;
}

// ──── JSON BUILDER: หยิบ “แถวล่าสุด” สูงสุด ≈5s; เริ่มส่งเมื่อมี ≥48 แถว ────
void buildJsonPayloadLast5s(String& out) {
  out = "";

  int cap = winFilled ? WIN_ROWS : winIndex;      // จำนวนแถวที่มีจริง
  if (cap <= 0) return;

  const int want = (int)(TARGET_WINDOW_MS / SAMPLE_PERIOD_MS);  // ≈100 แถว ~5s
  int rows = (cap < want) ? cap : want;

  if (rows < MIN_ROWS_TO_SEND) return;            // ยังไม่พอให้โมเดล

  int base  = winFilled ? winIndex : 0;           // ตำแหน่งเก่าสุด
  int start = (base + cap - rows) % WIN_ROWS;     // เริ่มจากช่วงล่าสุด

  out.reserve(rows * WIN_FEATS * 8 + 32);
  out = "{\"features\":[";
  for (int i=0; i<rows; ++i) {
    int r = (start + i) % WIN_ROWS;
    out += '[';
    for (int c=0; c<WIN_FEATS; ++c) {
      out += String(winBuf[r][c], 6);
      if (c < WIN_FEATS-1) out += ',';
    }
    out += ']';
    if (i < rows-1) out += ',';
  }
  out += "]}";
}

// ──── ORIGINAL UTILS ───────────────────────────────────────────────────────────
void readAllFlexSensors(float* raw_values) {
  raw_values[0] = ads1015_2.readADC_SingleEnded(0);
  raw_values[1] = ads1015_1.readADC_SingleEnded(3);
  raw_values[2] = ads1015_1.readADC_SingleEnded(2);
  raw_values[3] = ads1015_1.readADC_SingleEnded(1);
  raw_values[4] = ads1015_1.readADC_SingleEnded(0);
}

void flexCalibration() { /* เหมือนเดิม — ตัดออกเพื่อความสั้น */ }

void printCountdown(int seconds, const char* message_prefix) {
  for (int i = seconds; i > 0; i--) { Serial.printf("%s %d...\n", message_prefix, i); delay(1000); }
}

void ADS1015_INITIALIZATION(){
  Serial.print("[Imotan Joe] Initializing ADS1015 #1 (0x48)...");
  if (!ads1015_1.begin(ADS1015_1_ADDRESS)) { Serial.println("❌ FAILED!"); while (1) delay(1000); }
  Serial.println("✅ OK.");
  Serial.print("[Imotan Joe] Initializing ADS1015 #2 (0x49)...");
  if (!ads1015_2.begin(ADS1015_2_ADDRESS)) { Serial.println("❌ FAILED!"); while (1) delay(1000); }
  Serial.println("✅ OK.");
}

void QMI8658_INITIALIZATION(){
  Serial.print("[Imotan Joe] Initializing QMI8658 IMU...");
  if (!imu.begin(SENSOR_SDA, SENSOR_SCL)) { Serial.println("❌ FAILED!"); while (1) delay(1000); }
  Serial.println("✅ OK.");
  imu.setAccelRange(QMI8658_ACCEL_RANGE_2G);
  imu.setAccelODR(QMI8658_ACCEL_ODR_1000HZ);
  imu.setGyroRange(QMI8658_GYRO_RANGE_256DPS);
  imu.setGyroODR(QMI8658_GYRO_ODR_1000HZ);
  imu.setAccelUnit_mps2(true);
  imu.setGyroUnit_rads(true);
  imu.enableSensors(QMI8658_ENABLE_ACCEL | QMI8658_ENABLE_GYRO);
}

void resetCsvTimestamp(){ Serial.println("[Imotan Joe] Resetting CSV Timestamp..."); start_timestamp = millis(); }
