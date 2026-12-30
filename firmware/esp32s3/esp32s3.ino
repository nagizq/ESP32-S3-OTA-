#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <Wire.h>

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#endif

#ifndef WIFI_SSID
#define WIFI_SSID "YOUR_WIFI_SSID"
#endif

#ifndef WIFI_PASS
#define WIFI_PASS "YOUR_WIFI_PASSWORD"
#endif

constexpr int I2C_SDA_PIN = 8;
constexpr int I2C_SCL_PIN = 9;
constexpr uint8_t VISION_I2C_ADDR = 0x62;

#ifdef LED_BUILTIN
constexpr int LED_PIN = LED_BUILTIN;
#else
constexpr int LED_PIN = 48;
#endif

const IPAddress UDP_TARGET_IP(192, 168, 11, 9);
constexpr uint16_t UDP_TARGET_PORT = 39540;
constexpr const char* OTA_HOSTNAME = "esp32s3-ota";

constexpr unsigned long POLL_INTERVAL_MS = 200UL;
constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 10000UL;

WiFiUDP udp;
unsigned long lastPollMs = 0;
unsigned long lastWifiRetryMs = 0;
unsigned long frameSeq = 0;
bool ledState = false;
bool visionReady = false;
bool scan0x28 = false;
bool scan0x62 = false;
bool scan0x79 = false;

uint8_t probeError(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission();
}

bool probeAddress(uint8_t addr) {
  return probeError(addr) == 0;
}

void updateI2cScan() {
  scan0x28 = probeAddress(0x28);
  scan0x62 = probeAddress(0x62);
  scan0x79 = probeAddress(0x79);
}

bool waitForVisionReady(unsigned long timeoutMs = 8000UL) {
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    if (probeAddress(VISION_I2C_ADDR)) {
      delay(150);
      if (probeAddress(VISION_I2C_ADDR)) {
        return true;
      }
    }
    ArduinoOTA.handle();
    delay(200);
  }
  return false;
}

// SSCMA I2C 読み出しの差し替えポイント（まずはステータス/生バイト確認を返す形）
bool readVisionRaw(uint8_t* outBuf, size_t len, size_t& outRead) {
  outRead = 0;
  if (!probeAddress(VISION_I2C_ADDR)) {
    return false;
  }
  size_t got = Wire.requestFrom(VISION_I2C_ADDR, static_cast<uint8_t>(len));
  while (Wire.available() && outRead < len) {
    outBuf[outRead++] = static_cast<uint8_t>(Wire.read());
  }
  return got > 0;
}

void sendUdpJson(const String& json) {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  udp.beginPacket(UDP_TARGET_IP, UDP_TARGET_PORT);
  udp.print(json);
  udp.endPacket();
}

void setupWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000UL) {
    delay(300);
  }
}

void setupOTA() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.begin();
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);

  setupWiFi();
  setupOTA();

  visionReady = waitForVisionReady(8000UL);
  updateI2cScan();

  String bootJson = String("{\"type\":\"boot\",\"ip\":\"") + WiFi.localIP().toString() +
                    "\",\"i2c_0x62\":" + (visionReady ? "true" : "false") + "}";
  sendUdpJson(bootJson);
}

void loop() {
  ArduinoOTA.handle();

  if (WiFi.status() != WL_CONNECTED) {
    unsigned long now = millis();
    if (now - lastWifiRetryMs >= WIFI_RETRY_INTERVAL_MS) {
      lastWifiRetryMs = now;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }

  unsigned long now = millis();
  if (now - lastPollMs >= POLL_INTERVAL_MS) {
    lastPollMs = now;
    frameSeq++;

    if (frameSeq % 50 == 0) {
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    }

    uint8_t i2cErr = probeError(VISION_I2C_ADDR);
    scan0x62 = (i2cErr == 0);
    scan0x28 = probeAddress(0x28);
    scan0x79 = probeAddress(0x79);

    uint8_t buf[32] = {0};
    size_t readLen = 0;
    bool ok = readVisionRaw(buf, sizeof(buf), readLen);
    if (!ok) {
      visionReady = (i2cErr == 0);
    } else {
      visionReady = true;
    }

    String json = "{\"type\":\"vision_probe\",\"seq\":" + String(frameSeq) +
                  ",\"i2c_err\":" + String(i2cErr) +
                  ",\"ok\":" + (ok ? "true" : "false") +
                  ",\"addr\":\"0x62\",\"bytes\":" + String(readLen) +
                  ",\"led\":" + (ledState ? "1" : "0") +
                  ",\"scan\":{\"0x28\":" + (scan0x28 ? "true" : "false") +
                  ",\"0x62\":" + (scan0x62 ? "true" : "false") +
                  ",\"0x79\":" + (scan0x79 ? "true" : "false") + "}}";
    sendUdpJson(json);
  }
}
