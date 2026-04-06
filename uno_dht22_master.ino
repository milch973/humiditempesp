// ============================================================
//  FILE: uno_dht22_master.ino
//  Upload this to the Arduino Uno
//
//  ROLE: Reads all 4x DHT22 sensors, packages readings as JSON,
//        and sends them to the ESP-01 over SoftwareSerial once
//        per minute. Also receives status messages from the ESP.
//
// ──────────────────────────────────────────────────────────────
//  FULL SYSTEM WIRING DIAGRAM
// ──────────────────────────────────────────────────────────────
//
//  ┌─────────────────────────────────────────────────────────┐
//  │                   Arduino Uno                           │
//  │                                                         │
//  │  D2 ──── DHT22 #1 DATA  (+ 10kΩ pullup to 5V)         │
//  │  D3 ──── DHT22 #2 DATA  (+ 10kΩ pullup to 5V)         │
//  │  D4 ──── DHT22 #3 DATA  (+ 10kΩ pullup to 5V)         │
//  │  D5 ──── DHT22 #4 DATA  (+ 10kΩ pullup to 5V)         │
//  │                                                         │
//  │  5V  ──── DHT22 #1-4 VCC (all 4 sensors share)        │
//  │  GND ──── DHT22 #1-4 GND (all 4 sensors share)        │
//  │                                                         │
//  │  D8  (SW TX) ──────────────────── ESP-01 RX            │
//  │  D9  (SW RX) ──── [3.3V divider] ─ ESP-01 TX          │
//  │                                                         │
//  │  3.3V ──── ESP-01 VCC + ESP-01 CH_PD (EN)             │
//  │  GND  ──── ESP-01 GND                                  │
//  └─────────────────────────────────────────────────────────┘
//
//  VOLTAGE DIVIDER on D9/SW-RX line (ESP TX → Uno RX):
//  ESP-01 TX outputs 3.3V logic. The Uno RX tolerates this
//  natively on most boards, but a divider is safer:
//
//    ESP-01 TX ──┬── 10kΩ ──── Uno D9
//                └── 20kΩ ──── GND
//
//  CRITICAL: Uno D8 (TX → ESP RX) must be 3.3V.
//  Use a voltage divider on this line too:
//
//    Uno D8 ────── 10kΩ ──┬──── ESP-01 RX
//                         └──── 20kΩ ──── GND
//
//  WHY: ESP-01 GPIO pins are NOT 5V tolerant. Driving RX with
//  5V from the Uno will damage the ESP-01 over time.
//
//  ESP-01 ADAPTER BOARD NOTE:
//  Many ESP-01 adapter boards include a 3.3V regulator and level
//  shifters. If yours does, you may not need external dividers —
//  check your adapter's datasheet. Connect the adapter's TX/RX
//  breakout pins to Uno D8/D9 as shown above.
//
//  GPIO0 and GPIO2 on the ESP-01 should be left unconnected
//  (or pulled HIGH) — they are not used in this sketch.
//  GPIO0 must NOT be pulled LOW at boot (that enters flash mode).
//
// ──────────────────────────────────────────────────────────────
//  REQUIRED LIBRARIES  (Tools → Manage Libraries)
// ──────────────────────────────────────────────────────────────
//  • DHT sensor library      by Adafruit
//  • Adafruit Unified Sensor by Adafruit
//
//  SoftwareSerial is included with the Arduino IDE.
//
// ──────────────────────────────────────────────────────────────
//  SERIAL PROTOCOL (Uno ↔ ESP-01)
// ──────────────────────────────────────────────────────────────
//  Uno → ESP every 60 s (newline-terminated JSON):
//  {"s1":{"t":21.4,"h":55.2},"s2":{"t":22.1,"h":53.8},
//   "s3":{"t":20.9,"h":57.1},"s4":{"t":21.7,"h":54.4}}
//
//  ESP → Uno (status lines for debug, printed to USB Serial):
//  STATUS:wifi_ok
//  STATUS:mqtt_ok
//  STATUS:publish_ok
//  STATUS:wifi_fail
//  STATUS:mqtt_fail
// ============================================================

#include <SoftwareSerial.h>
#include <DHT.h>

// ── SoftwareSerial pins ──────────────────────────────────────
#define SW_TX_PIN  8    // Uno D8 → ESP-01 RX  (via voltage divider!)
#define SW_RX_PIN  9    // Uno D9 ← ESP-01 TX
#define ESP_BAUD   9600 // Keep low for SoftwareSerial reliability

// ── DHT22 sensor pins ────────────────────────────────────────
#define DHTTYPE     DHT22
#define DHT1_PIN    2
#define DHT2_PIN    3
#define DHT3_PIN    4
#define DHT4_PIN    5

// ── Timing ───────────────────────────────────────────────────
const unsigned long PUBLISH_INTERVAL = 60000UL;   // 60 seconds
const unsigned long SERIAL_TIMEOUT   =  2000UL;   // read timeout from ESP

// ── Globals ──────────────────────────────────────────────────
SoftwareSerial espSerial(SW_RX_PIN, SW_TX_PIN);

DHT dht1(DHT1_PIN, DHTTYPE);
DHT dht2(DHT2_PIN, DHTTYPE);
DHT dht3(DHT3_PIN, DHTTYPE);
DHT dht4(DHT4_PIN, DHTTYPE);

unsigned long lastPublish = 0;

// ── Sensor reading result ────────────────────────────────────
struct SensorReading {
  float temp;
  float hum;
  bool  valid;
};

// ════════════════════════════════════════════════════════════════
//  Read one DHT22 with up to 3 retries
// ════════════════════════════════════════════════════════════════
SensorReading readDHT(DHT& sensor, int num) {
  SensorReading r = {0.0f, 0.0f, false};

  for (int attempt = 1; attempt <= 3; attempt++) {
    float h = sensor.readHumidity();
    float t = sensor.readTemperature();   // Celsius

    if (isnan(h) || isnan(t)) {
      Serial.print(F("[DHT"));
      Serial.print(num);
      Serial.print(F("] Read error, attempt "));
      Serial.println(attempt);
    } else if (t < -40.0f || t > 80.0f || h < 0.0f || h > 100.0f) {
      Serial.print(F("[DHT"));
      Serial.print(num);
      Serial.print(F("] Out of range  T="));
      Serial.print(t, 1);
      Serial.print(F("  H="));
      Serial.println(h, 1);
    } else {
      r.temp  = t;
      r.hum   = h;
      r.valid = true;
      return r;
    }
    delay(2500);   // DHT22 minimum sample period
  }

  Serial.print(F("[DHT"));
  Serial.print(num);
  Serial.println(F("] All attempts failed"));
  return r;
}

// ════════════════════════════════════════════════════════════════
//  Build and send JSON to ESP-01 over SoftwareSerial
// ════════════════════════════════════════════════════════════════
void sendReadingsToESP(SensorReading r[4]) {
  // Build JSON string manually (no ArduinoJson needed, saves RAM)
  // Format: {"s1":{"t":21.4,"h":55.2},"s2":...,"s3":...,"s4":...}

  char buf[160];
  char s1[30], s2[30], s3[30], s4[30];

  // Helper lambda-style: format one sensor block
  // Invalid sensors send null so the ESP can skip publishing them
  auto sensorJson = [](char* out, int len, const SensorReading& r) {
    if (r.valid) {
      snprintf(out, len, "{\"t\":%.1f,\"h\":%.1f}", r.temp, r.hum);
    } else {
      snprintf(out, len, "null");
    }
  };

  sensorJson(s1, sizeof(s1), r[0]);
  sensorJson(s2, sizeof(s2), r[1]);
  sensorJson(s3, sizeof(s3), r[2]);
  sensorJson(s4, sizeof(s4), r[3]);

  snprintf(buf, sizeof(buf),
           "{\"s1\":%s,\"s2\":%s,\"s3\":%s,\"s4\":%s}",
           s1, s2, s3, s4);

  Serial.print(F("[UNO] Sending → "));
  Serial.println(buf);

  espSerial.println(buf);   // println adds \n which ESP uses as delimiter
}

// ════════════════════════════════════════════════════════════════
//  Read any status lines returned by the ESP
// ════════════════════════════════════════════════════════════════
void readESPStatus() {
  unsigned long start = millis();
  String line = "";

  while (millis() - start < SERIAL_TIMEOUT) {
    while (espSerial.available()) {
      char c = (char)espSerial.read();
      if (c == '\n') {
        line.trim();
        if (line.length() > 0) {
          Serial.print(F("[ESP] "));
          Serial.println(line);
        }
        line = "";
        start = millis();   // reset timeout on activity
      } else {
        line += c;
      }
    }
  }
}

// ════════════════════════════════════════════════════════════════
//  Setup
// ════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println(F("================================================"));
  Serial.println(F("  Arduino Uno — DHT22 Master / ESP-01 Bridge"));
  Serial.println(F("================================================"));

  dht1.begin();
  dht2.begin();
  dht3.begin();
  dht4.begin();

  espSerial.begin(ESP_BAUD);
  Serial.println(F("[UNO] SoftwareSerial started"));

  // Wait for ESP-01 to boot and connect (it prints STATUS lines)
  Serial.println(F("[UNO] Waiting for ESP-01 to initialise (10s)..."));
  delay(10000);
  readESPStatus();

  // Trigger first publish immediately on boot
  lastPublish = millis() - PUBLISH_INTERVAL;
}

// ════════════════════════════════════════════════════════════════
//  Loop
// ════════════════════════════════════════════════════════════════
void loop() {
  // Check for any async messages from the ESP (e.g. reconnect events)
  if (espSerial.available()) {
    readESPStatus();
  }

  if (millis() - lastPublish >= PUBLISH_INTERVAL) {
    lastPublish = millis();

    Serial.println(F("\n[UNO] Reading sensors..."));
    SensorReading readings[4];
    readings[0] = readDHT(dht1, 1);
    readings[1] = readDHT(dht2, 2);
    readings[2] = readDHT(dht3, 3);
    readings[3] = readDHT(dht4, 4);

    sendReadingsToESP(readings);

    // Give ESP time to process and publish, then read its response
    delay(3000);
    readESPStatus();
  }
}
