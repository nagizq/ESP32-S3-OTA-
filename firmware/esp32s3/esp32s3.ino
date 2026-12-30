#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <Wire.h>

// ============================================================================
// Wi-Fi 認証情報の設定（ビルド時マクロ / 別ヘッダでの分離に対応）
//
// 1. 別ヘッダで分離する場合:
//    このスケッチと同じディレクトリに `wifi_secrets.h` を作成し、以下を定義してください
//    （`wifi_secrets.h` は .gitignore に追加してリポジトリにコミットしないことを推奨します）:
//      #pragma once
//      #define WIFI_SSID "your-ssid"
//      #define WIFI_PASS "your-password"
//
// 2. ビルド時マクロで注入する場合（CI / GitHub Actions 等）:
//    arduino-cli compile の --build-property で以下のように渡すことができます:
//      --build-property 'compiler.cpp.extra_flags=-DWIFI_SSID="your-ssid" -DWIFI_PASS="your-password"'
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

// ============================================================================
// ハードウェア / ネットワーク設定
// ============================================================================
constexpr int I2C_SDA_PIN = 8;
constexpr int I2C_SCL_PIN = 9;

#ifdef LED_BUILTIN
constexpr int LED_PIN = LED_BUILTIN;
#else
constexpr int LED_PIN = 48; // ESP32-S3 ボードに合わせて必要に応じて変更してください
#endif

constexpr unsigned long BLINK_INTERVAL_MS = 10000UL; // 10秒間隔

const IPAddress UDP_TARGET_IP(192, 168, 11, 9);
constexpr uint16_t UDP_TARGET_PORT = 39540;
constexpr const char* OTA_HOSTNAME = "esp32s3-ota";

WiFiUDP udp;
unsigned long lastBlinkMs = 0;
bool ledState = false;

void sendUdpMessage(const String& msg) {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  udp.beginPacket(UDP_TARGET_IP, UDP_TARGET_PORT);
  udp.print(msg);
  udp.endPacket();
}

String scanI2C() {
  String result = "I2C scan (SDA=GPIO" + String(I2C_SDA_PIN) + ", SCL=GPIO" + String(I2C_SCL_PIN) + "): ";
  int foundCount = 0;

  for (uint8_t address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    uint8_t error = Wire.endTransmission();

    if (error == 0) {
      if (foundCount > 0) {
        result += ", ";
      }
      result += "0x";
      if (address < 16) {
        result += "0";
      }
      result += String(address, HEX);
      foundCount++;
    }
  }

  if (foundCount == 0) {
    result += "no devices found";
  }

  Serial.println(result);
  return result;
}

void setupWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Connecting to Wi-Fi");
  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000UL) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Wi-Fi connected. IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Wi-Fi connection timeout. Continuing without network...");
  }
}

void setupOTA() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);

  ArduinoOTA
    .onStart([]() {
      String type = (ArduinoOTA.getCommand() == U_FLASH) ? "sketch" : "filesystem";
      Serial.println("OTA Start updating " + type);
    })
    .onEnd([]() {
      Serial.println("\nOTA End");
    })
    .onProgress([](unsigned int progress, unsigned int total) {
      Serial.printf("OTA Progress: %u%%\r", (progress / (total / 100)));
    })
    .onError([](ota_error_t error) {
      Serial.printf("OTA Error[%u]: ", error);
      if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
      else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
      else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
      else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
      else if (error == OTA_END_ERROR) Serial.println("End Failed");
    });

  ArduinoOTA.begin();
  Serial.println("ArduinoOTA ready");
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  String i2cSummary = scanI2C();

  setupWiFi();
  setupOTA();

  sendUdpMessage("[BOOT] " + i2cSummary);
  lastBlinkMs = millis();
}

void loop() {
  ArduinoOTA.handle();

  unsigned long now = millis();
  if (now - lastBlinkMs >= BLINK_INTERVAL_MS) {
    lastBlinkMs = now;
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState ? HIGH : LOW);

    String i2cSummary = scanI2C();
    String payload = "[HEARTBEAT] LED=" + String(ledState ? "ON" : "OFF") + " | " + i2cSummary;
    Serial.println(payload);
    sendUdpMessage(payload);
  }
}
