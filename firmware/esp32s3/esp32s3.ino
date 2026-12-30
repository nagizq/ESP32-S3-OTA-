#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <Wire.h>

// 切り分け用マクロ: 0 = SSCMA begin/invoke を呼ばず 0x62 endTransmission(true) のみ計測
#ifndef ENABLE_SSCMA_PROBE
#define ENABLE_SSCMA_PROBE 0
#endif

#if ENABLE_SSCMA_PROBE && __has_include(<Seeed_Arduino_SSCMA.h>)
#define USE_SSCMA_LIBRARY 1
#include <Seeed_Arduino_SSCMA.h>
#else
#define USE_SSCMA_LIBRARY 0
#endif

// ============================================================================
// Wi-Fi 認証情報の設定（ビルド時マクロ / 別ヘッダでの分離を維持）
// 1. 別ヘッダ: 同ディレクトリに `wifi_secrets.h` を配置して WIFI_SSID / WIFI_PASS を定義
// 2. ビルド時マクロ: -DWIFI_SSID="..." -DWIFI_PASS="..." で注入
// ============================================================================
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
constexpr uint32_t I2C_CLOCK_HZ = 100000UL;
constexpr uint16_t I2C_TIMEOUT_MS = 1000;
constexpr bool ENABLE_FULL_I2C_SCAN = false;

#ifdef LED_BUILTIN
constexpr int LED_PIN = LED_BUILTIN;
#else
constexpr int LED_PIN = 48;
#endif

const IPAddress UDP_TARGET_IP(192, 168, 11, 9);
constexpr uint16_t UDP_TARGET_PORT = 39540;
constexpr const char* OTA_HOSTNAME = "esp32s3-ota";

constexpr unsigned long POLL_INTERVAL_MS = 1000UL;
constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 10000UL;
constexpr unsigned long I2C_RECOVERY_COOLDOWN_MS = 5000UL;
constexpr uint8_t I2C_FAIL_THRESHOLD = 5;

WiFiUDP udp;
unsigned long lastPollMs = 0;
unsigned long lastWifiRetryMs = 0;
unsigned long lastI2cRecoveryMs = 0;
unsigned long recoveryCount = 0;
unsigned long frameSeq = 0;
unsigned long consecutiveOkCount = 0;
uint8_t consecutiveI2cFailures = 0;
bool ledState = false;
bool visionReady = false;
bool scan0x28 = false;
bool scan0x62 = false;
bool scan0x79 = false;

#if USE_SSCMA_LIBRARY
SSCMA AI;
bool sscmaInitialized = false;
#endif

uint8_t probeError(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission(true);
}

bool probeAddress(uint8_t addr) {
  return probeError(addr) == 0;
}

void initI2cBus() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
}

// SDA が Low に張り付いたスレーブを解放するため SCL に最大9クロック送出し、Wire を再初期化する
void recoverI2cBus() {
  unsigned long now = millis();
  if (now - lastI2cRecoveryMs < I2C_RECOVERY_COOLDOWN_MS) {
    return;
  }
  lastI2cRecoveryMs = now;
  recoveryCount++;

  Wire.end();

  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, OUTPUT);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);

  for (int i = 0; i < 9; i++) {
    if (digitalRead(I2C_SDA_PIN) == HIGH) {
      break;
    }
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
  }

  // STOP コンディション相当の解放
  pinMode(I2C_SDA_PIN, OUTPUT);
  digitalWrite(I2C_SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(I2C_SDA_PIN, HIGH);
  delayMicroseconds(5);

  initI2cBus();

#if USE_SSCMA_LIBRARY
  sscmaInitialized = false;
#endif
}

void updateI2cScan() {
  if (!ENABLE_FULL_I2C_SCAN) {
    scan0x62 = probeAddress(VISION_I2C_ADDR);
    return;
  }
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

  initI2cBus();
  setupWiFi();
  setupOTA();

  visionReady = waitForVisionReady(8000UL);
  updateI2cScan();

#if USE_SSCMA_LIBRARY
  if (visionReady) {
    sscmaInitialized = AI.begin(&Wire);
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);
  }
#endif

  String bootJson = String("{\"type\":\"boot\",\"ip\":\"") + WiFi.localIP().toString() +
                    "\",\"i2c_0x62\":" + (visionReady ? "true" : "false") +
                    ",\"sscma\":" + (USE_SSCMA_LIBRARY ? "true" : "false") + "}";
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

    if (frameSeq % 10 == 0) {
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    }

    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    uint8_t i2cErr = probeError(VISION_I2C_ADDR);
    scan0x62 = (i2cErr == 0);
    if (ENABLE_FULL_I2C_SCAN) {
      scan0x28 = probeAddress(0x28);
      scan0x79 = probeAddress(0x79);
    }

    bool ok = false;
    bool recovered = false;

#if USE_SSCMA_LIBRARY
    size_t boxesCount = 0;
    size_t classesCount = 0;
    size_t keypointsCount = 0;

    if (i2cErr == 0) {
      if (!sscmaInitialized) {
        sscmaInitialized = AI.begin(&Wire);
        Wire.setClock(I2C_CLOCK_HZ);
        Wire.setTimeOut(I2C_TIMEOUT_MS);
      }
      if (sscmaInitialized && AI.invoke(1, false, false) == CMD_OK) {
        ok = true;
        boxesCount = AI.boxes().size();
        classesCount = AI.classes().size();
        keypointsCount = AI.keypoints().size();
      }
    }
#else
    // 切り分けモード: endTransmission(true) のみで 0x62 の応答を確認
    ok = (i2cErr == 0);
#endif

    if (i2cErr != 0 || !ok) {
      consecutiveOkCount = 0;
      if (consecutiveI2cFailures < 255) {
        consecutiveI2cFailures++;
      }
      if (consecutiveI2cFailures >= I2C_FAIL_THRESHOLD) {
        recoverI2cBus();
        recovered = true;
        consecutiveI2cFailures = 0;
      }
      visionReady = false;
    } else {
      consecutiveOkCount++;
      consecutiveI2cFailures = 0;
      visionReady = true;
    }

    unsigned long uptimeMs = millis();
    unsigned long sinceRecoveryMs = (recoveryCount > 0) ? (uptimeMs - lastI2cRecoveryMs) : 0;

    String json = "{\"type\":\"vision_probe\",\"seq\":" + String(frameSeq) +
                  ",\"i2c_err\":" + String(i2cErr) +
                  ",\"ok\":" + (ok ? "true" : "false") +
                  ",\"ok_streak\":" + String(consecutiveOkCount) +
                  ",\"addr\":\"0x62\"" +
                  ",\"i2c_0x62\":" + (scan0x62 ? "true" : "false") +
#if USE_SSCMA_LIBRARY
                  ",\"sscma\":true" +
                  ",\"sscma_init\":" + (sscmaInitialized ? "true" : "false") +
                  ",\"boxes\":" + String(boxesCount) +
                  ",\"classes\":" + String(classesCount) +
                  ",\"keypoints\":" + String(keypointsCount) +
#else
                  ",\"sscma\":false" +
#endif
                  ",\"recovered\":" + (recovered ? "true" : "false") +
                  ",\"recovery_cnt\":" + String(recoveryCount) +
                  ",\"since_recovery_ms\":" + String(sinceRecoveryMs) +
                  ",\"uptime_ms\":" + String(uptimeMs) +
                  ",\"led\":" + (ledState ? "1" : "0");

    if (ENABLE_FULL_I2C_SCAN) {
      json += String(",\"scan\":{\"0x28\":") + (scan0x28 ? "true" : "false") +
              ",\"0x62\":" + (scan0x62 ? "true" : "false") +
              ",\"0x79\":" + (scan0x79 ? "true" : "false") + "}";
    }
    json += "}";

    sendUdpJson(json);
  }
}
