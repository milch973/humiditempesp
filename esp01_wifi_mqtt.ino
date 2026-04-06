// ============================================================
//  FILE: esp01_wifi_mqtt.ino
//  Upload this to the ESP-01 module
//
//  ROLE: Receives sensor JSON from the Arduino Uno over hardware
//        Serial (its only UART), parses it, and publishes each
//        sensor's temperature & humidity to Home Assistant via
//        MQTT with full auto-discovery support.
//
// ──────────────────────────────────────────────────────────────
//  IMPORTANT — UPLOADING TO ESP-01
// ──────────────────────────────────────────────────────────────
//  The ESP-01's hardware Serial (GPIO1=TX, GPIO3=RX) is used at
//  runtime to talk to the Uno. This is the SAME port used for
//  flashing. You MUST disconnect the Uno's SoftwareSerial wires
//  from the ESP-01 RX/TX pins before flashing, then reconnect.
//
//  Flash mode wiring (ESP-01 adapter or bare module):
//    Programmer TX  → ESP-01 RX  (GPIO3)
//    Programmer RX  → ESP-01 TX  (GPIO1)
//    Programmer GND → ESP-01 GND
//    Programmer 3V3 → ESP-01 VCC + CH_PD(EN)
//    GND            → ESP-01 GPIO0   ← ONLY during flash, remove after
//
//  BOARD SETTINGS (Tools menu in Arduino IDE):
//    Board         : Generic ESP8266 Module
//    Flash Size    : 1MB (FS: 64KB)
//    Upload Speed  : 115200
//    CPU Frequency : 80 MHz
//    Reset Method  : dtr
//
//  BOARD PACKAGE URL (File → Preferences → Additional Boards URL):
//  https://arduino.esp8266.com/stable/package_esp8266com_index.json
//
// ──────────────────────────────────────────────────────────────
//  REQUIRED LIBRARIES  (Tools → Manage Libraries)
// ──────────────────────────────────────────────────────────────
//  • PubSubClient  by Nick O'Leary
//  • ArduinoJson   by Benoit Blanchon  (v6.x)
//
// ──────────────────────────────────────────────────────────────
//  SERIAL PROTOCOL (received from Uno)
// ──────────────────────────────────────────────────────────────
//  Newline-terminated JSON, one packet per minute:
//  {"s1":{"t":21.4,"h":55.2},"s2":{"t":22.1,"h":53.8},
//   "s3":{"t":20.9,"h":57.1},"s4":null}
//
//  A sensor value of null means the Uno couldn't read that
//  sensor — the ESP skips publishing for that sensor only.
// ============================================================

#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

// ════════════════════════════════════════════════════════════════
//  ★  CONFIGURATION  ★
// ════════════════════════════════════════════════════════════════

// Device identifier — used in all MQTT topics and HA entity IDs.
// Must be unique if you run multiple nodes on the same broker.
// No spaces or slashes. Examples: "living_room", "garage", "shed"
#define DEVICE_ID   "geckoduino"

// Human-readable name shown in the Home Assistant UI
#define LOCATION    "Gecko Humidity Sense"

// Number of DHT22 sensors (1–4). All 4 wired? Leave as 4.
#define NUM_SENSORS 4

// WiFi
const char* WIFI_SSID     = "Leilo";
const char* WIFI_PASSWORD = "billytheg0at";

// MQTT broker (your Home Assistant IP address)
const char* MQTT_SERVER   = "192.168.1.209";   // ← change to your HA IP
const int   MQTT_PORT     = 1883;
const char* MQTT_USER     = "maddie";        // HA MQTT username
const char* MQTT_PASS     = "2007ttr230";    // HA MQTT password

// ════════════════════════════════════════════════════════════════
//  MQTT topics  (auto-derived — do not edit)
// ════════════════════════════════════════════════════════════════
// Sensor state topics  e.g. esp01/living_room/sensor1
#define TOPIC_BASE    "esp01/" DEVICE_ID
#define TOPIC_AVAIL   TOPIC_BASE "/status"
#define TOPIC_S1      TOPIC_BASE "/sensor1"
#define TOPIC_S2      TOPIC_BASE "/sensor2"
#define TOPIC_S3      TOPIC_BASE "/sensor3"
#define TOPIC_S4      TOPIC_BASE "/sensor4"

// HA Discovery prefix
#define DISC_PREFIX   "homeassistant/sensor/" DEVICE_ID

// ════════════════════════════════════════════════════════════════
//  Timing & resilience
// ════════════════════════════════════════════════════════════════
const unsigned long MQTT_RETRY_DELAY  =  5000UL;
const int           MQTT_MAX_RETRIES  =     5;
const unsigned long WIFI_TIMEOUT      = 30000UL;
const size_t        SERIAL_BUF_SIZE   =   180;   // max JSON from Uno

// ════════════════════════════════════════════════════════════════
//  Globals
// ════════════════════════════════════════════════════════════════
WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

bool  discoveryDone = false;
char  serialBuf[SERIAL_BUF_SIZE];
int   serialPos = 0;

const char* sensorTopics[4] = { TOPIC_S1, TOPIC_S2, TOPIC_S3, TOPIC_S4 };

// ════════════════════════════════════════════════════════════════
//  WiFi
// ════════════════════════════════════════════════════════════════
void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.print("STATUS:wifi_connecting\n");
  WiFi.mode(WIFI_STA);
  WiFi.hostname("esp01-" DEVICE_ID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    if (millis() - start > WIFI_TIMEOUT) {
      Serial.print("STATUS:wifi_timeout\n");
      ESP.restart();
    }
  }
  Serial.print("STATUS:wifi_ok\n");
}

// ════════════════════════════════════════════════════════════════
//  MQTT Discovery
// ════════════════════════════════════════════════════════════════
void publishDiscovery(int sensorNum, bool isTemp) {
  // sensorNum is 1-based for display; index is 0-based internally
  char discTopic[80], uniqueId[52], name[72], payload[620];
  const char* stateTopic = sensorTopics[sensorNum - 1];

  snprintf(uniqueId, sizeof(uniqueId),
           "%s_s%d_%s", DEVICE_ID, sensorNum, isTemp ? "temp" : "hum");

  snprintf(name, sizeof(name),
           "%s Sensor %d %s", LOCATION, sensorNum,
           isTemp ? "Temperature" : "Humidity");

  snprintf(discTopic, sizeof(discTopic),
           "homeassistant/sensor/%s_s%d_%s/config",
           DEVICE_ID, sensorNum, isTemp ? "temp" : "hum");

  snprintf(payload, sizeof(payload),
    "{"
      "\"name\":\"%s\","
      "\"unique_id\":\"%s\","
      "\"device_class\":\"%s\","
      "\"state_topic\":\"%s\","
      "\"value_template\":\"{{ value_json.%s }}\","
      "\"unit_of_measurement\":\"%s\","
      "\"icon\":\"%s\","
      "\"availability_topic\":\"" TOPIC_AVAIL "\","
      "\"payload_available\":\"online\","
      "\"payload_not_available\":\"offline\","
      "\"device\":{"
        "\"identifiers\":[\"%s\"],"
        "\"name\":\"%s\","
        "\"model\":\"Uno + ESP-01 + 4x DHT22\","
        "\"manufacturer\":\"DIY\""
      "}"
    "}",
    name,
    uniqueId,
    isTemp ? "temperature" : "humidity",
    stateTopic,
    isTemp ? "temperature" : "humidity",
    isTemp ? "\u00b0C" : "%",      // °C or %
    isTemp ? "mdi:thermometer" : "mdi:water-percent",
    DEVICE_ID,
    LOCATION " Sensor Array"
  );

  mqtt.publish(discTopic, payload, true);   // retain = true
}

void publishAllDiscovery() {
  for (int i = 1; i <= NUM_SENSORS; i++) {
    publishDiscovery(i, true);    // temperature
    publishDiscovery(i, false);   // humidity
  }
  discoveryDone = true;
  Serial.print("STATUS:discovery_ok\n");
}

// ════════════════════════════════════════════════════════════════
//  MQTT connection
// ════════════════════════════════════════════════════════════════
void connectMQTT() {
  int retries = 0;
  while (!mqtt.connected()) {
    Serial.print("STATUS:mqtt_connecting\n");

    char clientId[32];
    snprintf(clientId, sizeof(clientId), "esp01_%s", DEVICE_ID);

    bool ok = mqtt.connect(
      clientId,
      MQTT_USER, MQTT_PASS,
      TOPIC_AVAIL, 1, true, "offline"   // Last-Will
    );

    if (ok) {
      mqtt.publish(TOPIC_AVAIL, "online", true);
      if (!discoveryDone) publishAllDiscovery();
      Serial.print("STATUS:mqtt_ok\n");
      return;
    }

    Serial.print("STATUS:mqtt_fail\n");
    if (++retries >= MQTT_MAX_RETRIES) {
      Serial.print("STATUS:mqtt_restart\n");
      ESP.restart();
    }
    delay(MQTT_RETRY_DELAY);
  }
}

// ════════════════════════════════════════════════════════════════
//  Parse JSON from Uno and publish to MQTT
// ════════════════════════════════════════════════════════════════
void processJsonPacket(const char* json) {
  // Expected format:
  // {"s1":{"t":21.4,"h":55.2},"s2":{"t":22.1,"h":53.8},...}
  // A null value means that sensor failed on the Uno side.

  StaticJsonDocument<256> doc;
  DeserializationError err = deserializeJson(doc, json);

  if (err) {
    Serial.print("STATUS:json_parse_fail\n");
    return;
  }

  const char* keys[4] = {"s1", "s2", "s3", "s4"};
  bool anyPublished = false;

  for (int i = 0; i < NUM_SENSORS; i++) {
    JsonVariant sensor = doc[keys[i]];

    if (sensor.isNull()) {
      // Uno reported this sensor as failed — skip
      continue;
    }

    float t = sensor["t"] | -999.0f;
    float h = sensor["h"] | -999.0f;

    if (t == -999.0f || h == -999.0f) continue;

    char payload[48];
    snprintf(payload, sizeof(payload),
             "{\"temperature\":%.1f,\"humidity\":%.1f}", t, h);

    if (mqtt.publish(sensorTopics[i], payload)) {
      anyPublished = true;
    }
  }

  if (anyPublished) {
    Serial.print("STATUS:publish_ok\n");
  } else {
    Serial.print("STATUS:publish_fail\n");
  }
}

// ════════════════════════════════════════════════════════════════
//  Non-blocking Serial reader — accumulates chars until \n
// ════════════════════════════════════════════════════════════════
void readSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == '\n') {
      // Complete line received — process it
      serialBuf[serialPos] = '\0';
      serialPos = 0;

      if (strlen(serialBuf) > 2) {   // ignore empty / noise lines
        connectWiFi();
        if (!mqtt.connected()) connectMQTT();
        processJsonPacket(serialBuf);
      }
      return;
    }

    if (c == '\r') continue;   // ignore carriage returns

    if (serialPos < (int)(SERIAL_BUF_SIZE - 1)) {
      serialBuf[serialPos++] = c;
    } else {
      // Buffer overflow — discard and reset
      serialPos = 0;
      Serial.print("STATUS:serial_overflow\n");
    }
  }
}

// ════════════════════════════════════════════════════════════════
//  Setup
// ════════════════════════════════════════════════════════════════
void setup() {
  // Hardware Serial is the only UART on ESP-01.
  // At runtime it communicates with the Uno.
  // During flashing the Uno's SoftwareSerial must be disconnected.
  Serial.begin(9600);
  delay(500);

  // Let the Uno know we are starting up
  Serial.print("STATUS:esp_boot\n");

  connectWiFi();
  mqtt.setServer(MQTT_SERVER, MQTT_PORT);
  mqtt.setBufferSize(700);   // discovery payloads exceed 256-byte default
  connectMQTT();

  Serial.print("STATUS:esp_ready\n");
}

// ════════════════════════════════════════════════════════════════
//  Loop
// ════════════════════════════════════════════════════════════════
void loop() {
  // Keep MQTT alive (handles keepalive pings)
  if (!mqtt.connected()) connectMQTT();
  mqtt.loop();

  // Non-blocking read of Serial data from Uno
  readSerial();
}
