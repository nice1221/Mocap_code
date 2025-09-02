
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Arduino.h>
#include <PubSubClient.h>

// ---------------- CONFIG ----------------
#define SLAVE_TIMEOUT_MS        1000
#define DEBUG_PRINT_JSON        0    // <-- 1 = print JSON ทั้งก้อน
const uint32_t PUBLISH_EVERY_MS = 500;  // 2 Hz

const char* WIFI_SSID     = "A33navadol";
const char* WIFI_PASSWORD = "P@ssw0rd";

const char* MQTT_BROKER   = "52.77.228.20";
const uint16_t MQTT_PORT  = 1883;
const char* MQTT_USER     = "";
const char* MQTT_PASS     = "";
const char* MQTT_TOPIC    = "imu/stream";
const char* MQTT_LWT      = "imu/stream/lwt";
const uint16_t MQTT_BUFFER_SIZE = 2048;
// ----------------------------------------

// โครงสร้างต้องเหมือนฝั่งส่งทุกตัว
typedef struct __attribute__((packed)) {
  uint32_t seq;
  uint32_t ts_ms;
  float ax1, ay1, az1, gx1, gy1, gz1;
  float ax2, ay2, az2, gx2, gy2, gz2;
  float ax3, ay3, az3, gx3, gy3, gz3;
  float ax4, ay4, az4, gx4, gy4, gz4;
  float ax5, ay5, az5, gx5, gy5, gz5;
  uint8_t isValid;
  uint8_t slav_online;
} SensorData;

static_assert(sizeof(SensorData) <= 250, "ESP-NOW payload too big!");

// ===== Global shared state =====
static volatile SensorData g_remote;     
static volatile bool g_remote_online = false;
static volatile uint32_t g_last_rx_ms = 0;
static volatile uint32_t g_rx_counter = 0;

WiFiClient espClient;
PubSubClient mqttClient(espClient);

unsigned long lastPublish = 0;
uint8_t last_src_mac[6] = {0};

// Buffer JSON ย้ายมา global
static char g_payload[1024];

// =================== ESP-NOW ===================
void IRAM_ATTR onDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if (len == sizeof(SensorData)) {
    memcpy((void*)&g_remote, incomingData, sizeof(SensorData));
    g_remote_online = (g_remote.slav_online != 0);
    g_last_rx_ms = millis();
    g_rx_counter++;
  }
}

bool initEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESP-NOW] init failed");
    return false;
  }
  esp_now_register_recv_cb(onDataRecv);
  Serial.println("[ESP-NOW] ready");
  return true;
}

// =================== Wi-Fi ===================
bool connectWiFi() {
  WiFi.mode(WIFI_STA);  
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.printf("[WiFi] Connecting to %s", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(200);
    Serial.print(".");
    yield();
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] Connected. IP: %s, RSSI: %d dBm, CH: %d\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI(), WiFi.channel());
    return true;
  } else {
    Serial.println("\n[WiFi] Connect timeout");
    return false;
  }
}

// =================== MQTT ===================
bool ensureMQTT() {
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setBufferSize(MQTT_BUFFER_SIZE);
  mqttClient.setKeepAlive(15);
  mqttClient.setSocketTimeout(2);

  if (WiFi.status() != WL_CONNECTED) return false;
  if (mqttClient.connected()) return true;

  String clientId = String("esp32-imu-rx-") + String((uint32_t)ESP.getEfuseMac(), HEX);
  const char* willMsg = "{\"status\":\"offline\"}";

  Serial.printf("[MQTT] Connecting to %s:%u ... ", MQTT_BROKER, MQTT_PORT);
  bool ok = mqttClient.connect(clientId.c_str(), MQTT_USER, MQTT_PASS, MQTT_LWT, 0, true, willMsg);

  if (ok) {
    Serial.println("OK");
    mqttClient.publish(MQTT_LWT, "{\"status\":\"online\"}", true);
  } else {
    Serial.printf("FAIL (rc=%d)\n", mqttClient.state());
  }
  return ok;
}

// =================== JSON ===================
bool publishJSON() {
  // copy ออกจาก volatile
  SensorData remote;
  bool online;
  uint32_t rx_count;
  noInterrupts();
  memcpy(&remote, (const void*)&g_remote, sizeof(SensorData));
  online = g_remote_online;
  rx_count = g_rx_counter;
  interrupts();

  int n = snprintf(g_payload, sizeof(g_payload),
    "{"
      "\"ts\":%lu,"
      "\"rx\":%lu,"
      "\"online\":%s,"
      "\"seq\":%lu,"
      "\"ts_remote\":%lu"
    "}",
    (unsigned long)millis(),
    (unsigned long)rx_count,
    online ? "true" : "false",
    (unsigned long)remote.seq,
    (unsigned long)remote.ts_ms
  );

  if (n <= 0 || n >= (int)sizeof(g_payload)) {
    Serial.printf("[MQTT] JSON overflow n=%d cap=%u\n", n, (unsigned)sizeof(g_payload));
    return false;
  }

#if DEBUG_PRINT_JSON
  Serial.printf("[MQTT] Payload: %s\n", g_payload);
#else
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 2000) {
    lastPrint = millis();
    Serial.printf("[MQTT] seq=%lu online=%d freeHeap=%u\n",
                  (unsigned long)remote.seq, online ? 1 : 0, ESP.getFreeHeap());
  }
#endif

  if (!ensureMQTT()) return false;

  bool ok = mqttClient.publish(MQTT_TOPIC, g_payload, false);
  if (!ok) {
    Serial.printf("[MQTT] publish FAIL len=%d rc=%d\n", n, mqttClient.state());
  }
  return ok;
}

// =================== Arduino Core ===================
void setup() {
  Serial.begin(115200);
  Serial.println("\n[Receiver] Boot");

  connectWiFi();
  initEspNow();
  ensureMQTT();

  memset((void*)&g_remote, 0, sizeof(g_remote));
  g_remote_online = false;
  g_last_rx_ms = millis();
}

void loop() {
  // timeout → offline
  if (g_remote_online && (millis() - g_last_rx_ms > SLAVE_TIMEOUT_MS)) {
    noInterrupts();
    g_remote_online = false;
    interrupts();
    Serial.println("[Receiver] Slave timeout → offline");
  }

  mqttClient.loop();

  unsigned long now = millis();
  if (now - lastPublish >= PUBLISH_EVERY_MS) {
    lastPublish = now;
    publishJSON();
  }

  delay(1);
  yield();
}
