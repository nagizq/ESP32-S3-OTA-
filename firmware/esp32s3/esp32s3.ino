#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <Wire.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <Seeed_Arduino_SSCMA.h>
#include <math.h>

#define USE_SSCMA_LIBRARY 1

// UART 受信テスト有効化フラグ: 0 = 無効（I2C 0x62 運用既定）, 1 = Serial1 (GPIO18/17) 有効
#ifndef VISION_IF_UART
#define VISION_IF_UART 0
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

// SSCMA I2C トランスポート定数 (Grove Vision AI V2: 0x62)
constexpr uint8_t SSCMA_FEATURE_TRANSPORT = 0x10;
constexpr uint8_t SSCMA_CMD_READ = 0x01;
constexpr uint8_t SSCMA_CMD_WRITE = 0x02;
constexpr uint8_t SSCMA_CMD_AVAILABLE = 0x03;
constexpr size_t SSCMA_I2C_CHUNK_BYTES = 64;
constexpr size_t SSCMA_I2C_READ_BUDGET_PER_LOOP = 512;
constexpr size_t SSCMA_RX_LINE_MAX = 6144;

constexpr unsigned long SSCMA_I2C_POLL_MS = 10UL;
constexpr unsigned long SSCMA_CMD_TIMEOUT_MS = 2500UL;
constexpr unsigned long SSCMA_STREAM_STALE_MS = 8000UL;
constexpr unsigned long SSCMA_BACKOFF_MS = 2000UL;
constexpr unsigned long POSE_UDP_MIN_INTERVAL_MS = 33UL; // 最大 ~30Hz にレート制限
constexpr unsigned long POSE_STALE_MS = 2000UL;
constexpr int KPT_COUNT_MIN_SCORE = 1; // valid_kpts 集計用 (score > 0)
constexpr int KPT_BONE_MIN_SCORE = 20; // ボーン角度算出用
constexpr unsigned long KPT_HOLD_MAX_MS = 400UL;

// UART1 オプション設定 (VISION_IF_UART == 1 時のみ使用)
constexpr int VISION_UART_RX_PIN = 18;
constexpr int VISION_UART_TX_PIN = 17;
constexpr uint32_t VISION_UART_BAUD = 921600UL;
constexpr size_t VISION_UART_RX_BUF_SIZE = 2048;
constexpr size_t VISION_UART_LINE_MAX = 512;
constexpr size_t VISION_UART_MAX_BYTES_PER_LOOP = 512;
constexpr unsigned long VISION_UART_LOG_INTERVAL_MS = 1000UL;

#ifdef LED_BUILTIN
constexpr int LED_PIN = LED_BUILTIN;
#else
constexpr int LED_PIN = 48;
#endif

constexpr const char* DEFAULT_TARGET_IP = "192.168.11.3";
constexpr uint16_t DEFAULT_TARGET_PORT = 39540;
constexpr unsigned long DEFAULT_POLL_MS = 1000UL;
constexpr unsigned long MIN_POLL_MS = 100UL;
constexpr unsigned long MAX_POLL_MS = 60000UL;

constexpr const char* OTA_HOSTNAME = "esp32s3-ota";
constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 10000UL;
constexpr unsigned long I2C_RECOVERY_COOLDOWN_MS = 5000UL;
constexpr uint8_t I2C_FAIL_THRESHOLD = 5;

constexpr size_t LOG_RING_SIZE = 64;
constexpr const char* PREF_NAMESPACE = "ota_cfg";

enum SscmaState : uint8_t {
  SSCMA_WAIT_I2C = 0,
  SSCMA_SEND_MODEL,
  SSCMA_WAIT_MODEL_ACK,
  SSCMA_SEND_INVOKE,
  SSCMA_STREAMING,
  SSCMA_BACKOFF
};

struct Keypoint2D {
  float x;      // 0..resW
  float y;      // 0..resH
  float nx;     // 0..1
  float ny;     // 0..1
  float cx;     // -1..+1 (center origin)
  float cy;     // -1..+1 (center origin, Y-up)
  int score;    // 0..100
  bool valid;         // score >= KPT_COUNT_MIN_SCORE (集計・出力用)
  bool boneValid;     // score >= KPT_BONE_MIN_SCORE またはキャッシュ有効 (ボーン算出用)
  unsigned long lastValidMs;
  unsigned long lastBoneValidMs;
};

struct BoneRot {
  const char* name;
  float deg;
  float qx;
  float qy;
  float qz;
  float qw;
  bool valid;
};

WiFiUDP udp;
WebServer server(80);
Preferences prefs;

IPAddress udpTargetIp(192, 168, 11, 3);
uint16_t udpTargetPort = DEFAULT_TARGET_PORT;
unsigned long pollIntervalMs = DEFAULT_POLL_MS;

unsigned long lastPollMs = 0;
unsigned long lastWifiRetryMs = 0;
unsigned long lastI2cRecoveryMs = 0;
unsigned long recoveryCount = 0;
String lastRecoveryTrigger = "none";
unsigned long frameSeq = 0;
unsigned long consecutiveOkCount = 0;
uint8_t consecutiveI2cFailures = 0;
uint8_t lastI2cErr = 0;
bool lastProbeOk = false;
bool ledState = false;
bool visionReady = false;
bool scan0x62 = false;

// SSCMA 状態機械・テレメトリ
SscmaState sscmaState = SSCMA_WAIT_I2C;
unsigned long sscmaStateChangedMs = 0;
unsigned long sscmaLastI2cPollMs = 0;
unsigned long sscmaLastEventMs = 0;
unsigned long sscmaLastRxByteMs = 0;
unsigned long sscmaLastValidPoseMs = 0;
unsigned long sscmaBeginAttempts = 0;
bool sscmaLastResult = false;
int sscmaLastErr = 0;
String sscmaStage = "wait_i2c";
unsigned long sscmaLastAttemptMs = 0;
unsigned long sscmaInvokeAttempts = 0;
unsigned long sscmaInvokeOkCount = 0;
unsigned long sscmaLastInvokeMs = 0;
unsigned long sscmaJsonErrCount = 0;
unsigned long sscmaTruncErrCount = 0;
unsigned long sscmaEmptyKptCount = 0;
unsigned long poseTxCount = 0;
unsigned long lastPoseTxMs = 0;
uint32_t i2cActiveClockHz = I2C_CLOCK_HZ;

String sscmaRxBuf = "";
int sscmaPerf[3] = {0, 0, 0};
int sscmaRes[2] = {240, 240};
int sscmaLastBoxCount = 0;
int sscmaLastKptPersonCount = 0;
int sscmaRawKptCount = 0;
int sscmaLastValidKptCount = 0;
int sscmaBoneKptCount = 0;
int sscmaKptScoreMax = 0;
int sscmaLastPersonScore = 0;
String sscmaKptReason = "init";

Keypoint2D kpts[17];
BoneRot bones[11];

#if VISION_IF_UART
String uartLineBuf = "";
unsigned long uartRxBytes = 0;
unsigned long uartLineCount = 0;
unsigned long uartDropCount = 0;
unsigned long uartLastRxMs = 0;
unsigned long uartInvokePassCount = 0;
unsigned long uartLastInvokePassMs = 0;
bool uartHasPersonScore = false;
float uartLastPersonScore = 0.0f;
unsigned long uartPersonScoreCount = 0;
String uartLastLine = "";
unsigned long uartLastLogMs = 0;
#endif

String logRing[LOG_RING_SIZE];
size_t logHead = 0;
size_t logCount = 0;

void pushLog(const String& entry) {
  logRing[logHead] = entry;
  logHead = (logHead + 1) % LOG_RING_SIZE;
  if (logCount < LOG_RING_SIZE) {
    logCount++;
  }
}

const char* sscmaStateName(SscmaState st) {
  switch (st) {
    case SSCMA_WAIT_I2C: return "wait_i2c";
    case SSCMA_SEND_MODEL: return "send_model";
    case SSCMA_WAIT_MODEL_ACK: return "wait_model_ack";
    case SSCMA_SEND_INVOKE: return "send_invoke";
    case SSCMA_STREAMING: return "streaming";
    case SSCMA_BACKOFF: return "backoff";
    default: return "unknown";
  }
}

void setSscmaState(SscmaState nextState, const char* stageLabel) {
  sscmaState = nextState;
  sscmaStateChangedMs = millis();
  sscmaStage = stageLabel;
}

void loadConfig() {
  prefs.begin(PREF_NAMESPACE, true);
  String ipStr = prefs.getString("target_ip", DEFAULT_TARGET_IP);
  uint16_t port = prefs.getUShort("target_port", DEFAULT_TARGET_PORT);
  unsigned long poll = prefs.getULong("poll_ms", DEFAULT_POLL_MS);
  prefs.end();

  IPAddress parsed;
  if (parsed.fromString(ipStr)) {
    udpTargetIp = parsed;
  } else {
    udpTargetIp.fromString(DEFAULT_TARGET_IP);
  }
  udpTargetPort = (port >= 1) ? port : DEFAULT_TARGET_PORT;
  if (poll < MIN_POLL_MS) poll = MIN_POLL_MS;
  if (poll > MAX_POLL_MS) poll = MAX_POLL_MS;
  pollIntervalMs = poll;
}

void saveConfig() {
  prefs.begin(PREF_NAMESPACE, false);
  prefs.putString("target_ip", udpTargetIp.toString());
  prefs.putUShort("target_port", udpTargetPort);
  prefs.putULong("poll_ms", pollIntervalMs);
  prefs.end();
}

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
  i2cActiveClockHz = Wire.getClock();
}

bool recoverI2cBus(const char* triggerSource) {
  unsigned long now = millis();
  if (now - lastI2cRecoveryMs < I2C_RECOVERY_COOLDOWN_MS) {
    return false;
  }
  lastI2cRecoveryMs = now;
  recoveryCount++;
  lastRecoveryTrigger = triggerSource;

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

  pinMode(I2C_SDA_PIN, OUTPUT);
  digitalWrite(I2C_SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(I2C_SDA_PIN, HIGH);
  delayMicroseconds(5);

  initI2cBus();
  sscmaRxBuf = "";
  setSscmaState(SSCMA_WAIT_I2C, "wait_i2c");
  return true;
}

bool waitForVisionReady(unsigned long timeoutMs = 5000UL) {
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    if (probeAddress(VISION_I2C_ADDR)) {
      delay(100);
      if (probeAddress(VISION_I2C_ADDR)) {
        return true;
      }
    }
    ArduinoOTA.handle();
    delay(150);
  }
  return false;
}

// ============================================================================
// SSCMA I2C トランスポート (0x62 / FEATURE_TRANSPORT=0x10)
// ============================================================================
bool sscmaI2cWriteCmd(const char* cmd) {
  size_t len = strlen(cmd);
  size_t offset = 0;
  while (offset < len) {
    size_t chunk = len - offset;
    if (chunk > SSCMA_I2C_CHUNK_BYTES) chunk = SSCMA_I2C_CHUNK_BYTES;

    Wire.beginTransmission(VISION_I2C_ADDR);
    Wire.write(SSCMA_FEATURE_TRANSPORT);
    Wire.write(SSCMA_CMD_WRITE);
    Wire.write(static_cast<uint8_t>(chunk >> 8));
    Wire.write(static_cast<uint8_t>(chunk & 0xFF));
    Wire.write(reinterpret_cast<const uint8_t*>(cmd + offset), chunk);
    Wire.write(static_cast<uint8_t>(0));
    Wire.write(static_cast<uint8_t>(0));
    uint8_t err = Wire.endTransmission(true);
    lastI2cErr = err;
    if (err != 0) {
      return false;
    }
    offset += chunk;
    delay(2);
  }
  return true;
}

int sscmaI2cAvailable() {
  Wire.beginTransmission(VISION_I2C_ADDR);
  Wire.write(SSCMA_FEATURE_TRANSPORT);
  Wire.write(SSCMA_CMD_AVAILABLE);
  Wire.write(static_cast<uint8_t>(0));
  Wire.write(static_cast<uint8_t>(0));
  Wire.write(static_cast<uint8_t>(0));
  Wire.write(static_cast<uint8_t>(0));
  uint8_t err = Wire.endTransmission(true);
  lastI2cErr = err;
  if (err != 0) {
    return -1;
  }
  delay(2);
  int got = Wire.requestFrom(VISION_I2C_ADDR, static_cast<uint8_t>(2));
  if (got < 2) {
    return 0;
  }
  uint8_t hi = static_cast<uint8_t>(Wire.read());
  uint8_t lo = static_cast<uint8_t>(Wire.read());
  return (static_cast<int>(hi) << 8) | lo;
}

int sscmaI2cReadChunk(uint8_t* outBuf, size_t maxLen) {
  if (maxLen > SSCMA_I2C_CHUNK_BYTES) maxLen = SSCMA_I2C_CHUNK_BYTES;
  Wire.beginTransmission(VISION_I2C_ADDR);
  Wire.write(SSCMA_FEATURE_TRANSPORT);
  Wire.write(SSCMA_CMD_READ);
  Wire.write(static_cast<uint8_t>(maxLen >> 8));
  Wire.write(static_cast<uint8_t>(maxLen & 0xFF));
  Wire.write(static_cast<uint8_t>(0));
  Wire.write(static_cast<uint8_t>(0));
  uint8_t err = Wire.endTransmission(true);
  lastI2cErr = err;
  if (err != 0) {
    return -1;
  }
  delay(2);
  int got = Wire.requestFrom(VISION_I2C_ADDR, static_cast<uint8_t>(maxLen));
  int idx = 0;
  while (Wire.available() && idx < got) {
    outBuf[idx++] = static_cast<uint8_t>(Wire.read());
  }
  return idx;
}

void sendUdpJson(const String& json, bool recordRing = true) {
  if (recordRing) {
    pushLog(json);
  }
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  udp.beginPacket(udpTargetIp, udpTargetPort);
  udp.print(json);
  udp.endPacket();
}

// ============================================================================
// 17点 COCO キーポイント正規化・ボーン回転算出・UDP 送信
// ============================================================================
void initPoseBuffers() {
  for (int i = 0; i < 17; i++) {
    kpts[i] = {120.0f, 120.0f, 0.5f, 0.5f, 0.0f, 0.0f, 0, false, false, 0, 0};
  }
  const char* names[11] = {
    "Hips", "Spine", "Head",
    "LeftUpperArm", "LeftLowerArm",
    "RightUpperArm", "RightLowerArm",
    "LeftUpperLeg", "LeftLowerLeg",
    "RightUpperLeg", "RightLowerLeg"
  };
  for (int i = 0; i < 11; i++) {
    bones[i] = {names[i], 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, false};
  }
}

void setBoneFromVector(int idx, const char* name, float dx, float dy, float refDeg, bool valid) {
  bones[idx].name = name;
  bones[idx].valid = valid;
  if (!valid || (fabsf(dx) < 1e-4f && fabsf(dy) < 1e-4f)) {
    bones[idx].deg = 0.0f;
    bones[idx].qx = 0.0f;
    bones[idx].qy = 0.0f;
    bones[idx].qz = 0.0f;
    bones[idx].qw = 1.0f;
    return;
  }
  float angleRad = atan2f(dy, dx);
  float angleDeg = angleRad * 57.2957795f - refDeg;
  while (angleDeg > 180.0f) angleDeg -= 360.0f;
  while (angleDeg < -180.0f) angleDeg += 360.0f;
  float halfRad = (angleDeg * 0.0174532925f) * 0.5f;
  bones[idx].deg = angleDeg;
  bones[idx].qx = 0.0f;
  bones[idx].qy = 0.0f;
  bones[idx].qz = sinf(halfRad);
  bones[idx].qw = cosf(halfRad);
}

void computeBonesFromKeypoints() {
  // 0:Hips (11->12 tilt)
  if (kpts[11].boneValid && kpts[12].boneValid) {
    setBoneFromVector(0, "Hips", kpts[12].cx - kpts[11].cx, kpts[12].cy - kpts[11].cy, 0.0f, true);
  } else {
    setBoneFromVector(0, "Hips", 0, 0, 0, false);
  }

  // 1:Spine (hip center -> shoulder center, vertical ref = +90deg in Y-up)
  bool hasHipMid = kpts[11].boneValid && kpts[12].boneValid;
  bool hasShMid = kpts[5].boneValid && kpts[6].boneValid;
  float hipCx = hasHipMid ? (kpts[11].cx + kpts[12].cx) * 0.5f : 0.0f;
  float hipCy = hasHipMid ? (kpts[11].cy + kpts[12].cy) * 0.5f : 0.0f;
  float shCx = hasShMid ? (kpts[5].cx + kpts[6].cx) * 0.5f : 0.0f;
  float shCy = hasShMid ? (kpts[5].cy + kpts[6].cy) * 0.5f : 0.0f;
  setBoneFromVector(1, "Spine", shCx - hipCx, shCy - hipCy, 90.0f, hasHipMid && hasShMid);

  // 2:Head (shoulder center -> nose(0))
  setBoneFromVector(2, "Head", kpts[0].cx - shCx, kpts[0].cy - shCy, 90.0f, hasShMid && kpts[0].boneValid);

  // 3,4: LeftUpperArm (5->7), LeftLowerArm (7->9)
  setBoneFromVector(3, "LeftUpperArm", kpts[7].cx - kpts[5].cx, kpts[7].cy - kpts[5].cy, -90.0f, kpts[5].boneValid && kpts[7].boneValid);
  setBoneFromVector(4, "LeftLowerArm", kpts[9].cx - kpts[7].cx, kpts[9].cy - kpts[7].cy, -90.0f, kpts[7].boneValid && kpts[9].boneValid);

  // 5,6: RightUpperArm (6->8), RightLowerArm (8->10)
  setBoneFromVector(5, "RightUpperArm", kpts[8].cx - kpts[6].cx, kpts[8].cy - kpts[6].cy, -90.0f, kpts[6].boneValid && kpts[8].boneValid);
  setBoneFromVector(6, "RightLowerArm", kpts[10].cx - kpts[8].cx, kpts[10].cy - kpts[8].cy, -90.0f, kpts[8].boneValid && kpts[10].boneValid);

  // 7,8: LeftUpperLeg (11->13), LeftLowerLeg (13->15)
  setBoneFromVector(7, "LeftUpperLeg", kpts[13].cx - kpts[11].cx, kpts[13].cy - kpts[11].cy, -90.0f, kpts[11].boneValid && kpts[13].boneValid);
  setBoneFromVector(8, "LeftLowerLeg", kpts[15].cx - kpts[13].cx, kpts[15].cy - kpts[13].cy, -90.0f, kpts[13].boneValid && kpts[15].boneValid);

  // 9,10: RightUpperLeg (12->14), RightLowerLeg (14->16)
  setBoneFromVector(9, "RightUpperLeg", kpts[14].cx - kpts[12].cx, kpts[14].cy - kpts[12].cy, -90.0f, kpts[12].boneValid && kpts[14].boneValid);
  setBoneFromVector(10, "RightLowerLeg", kpts[16].cx - kpts[14].cx, kpts[16].cy - kpts[14].cy, -90.0f, kpts[14].boneValid && kpts[16].boneValid);
}

void sendPoseUdpFrame(int validCount, int boneCount, bool poseOk) {
  unsigned long now = millis();
  if (now - lastPoseTxMs < POSE_UDP_MIN_INTERVAL_MS) {
    return;
  }
  lastPoseTxMs = now;
  poseTxCount++;

  bool hipsValid = kpts[11].boneValid && kpts[12].boneValid;
  float hipsCx = hipsValid ? (kpts[11].cx + kpts[12].cx) * 0.5f : 0.0f;
  float hipsCy = hipsValid ? (kpts[11].cy + kpts[12].cy) * 0.5f : 0.0f;

  String json;
  json.reserve(1360);
  json = "{\"type\":\"pose_frame\",\"seq\":" + String(poseTxCount) +
         ",\"ts_ms\":" + String(now) +
         ",\"ok\":" + String(poseOk ? "true" : "false") +
         ",\"raw_kpts\":" + String(sscmaRawKptCount) +
         ",\"valid_kpts\":" + String(validCount) +
         ",\"bone_kpts\":" + String(boneCount) +
         ",\"kpt_score_max\":" + String(sscmaKptScoreMax) +
         ",\"score\":" + String(sscmaLastPersonScore) +
         ",\"perf\":[" + String(sscmaPerf[0]) + "," + String(sscmaPerf[1]) + "," + String(sscmaPerf[2]) + "]" +
         ",\"res\":[" + String(sscmaRes[0]) + "," + String(sscmaRes[1]) + "]" +
         ",\"hips\":{\"cx\":" + String(hipsCx, 3) + ",\"cy\":" + String(hipsCy, 3) + ",\"valid\":" + String(hipsValid ? "true" : "false") + "}" +
         ",\"bones\":{";

  for (int i = 0; i < 11; i++) {
    if (i > 0) json += ",";
    json += "\"" + String(bones[i].name) + "\":{\"q\":[" +
            String(bones[i].qx, 4) + "," + String(bones[i].qy, 4) + "," +
            String(bones[i].qz, 4) + "," + String(bones[i].qw, 4) + "],\"deg\":" +
            String(bones[i].deg, 1) + ",\"valid\":" + String(bones[i].valid ? "true" : "false") + "}";
  }

  json += "},\"kpts\":[";
  for (int i = 0; i < 17; i++) {
    if (i > 0) json += ",";
    json += "[" + String(kpts[i].nx, 3) + "," + String(kpts[i].ny, 3) + "," +
            String(kpts[i].score) + "," + String(kpts[i].valid ? 1 : 0) + "]";
  }
  json += "]}";

  // pose_frame は高頻度のためリングバッファには記録せず UDP のみ送信（診断は vision_probe / sscma_event で記録）
  sendUdpJson(json, false);
}

void handleSscmaJsonLine(const String& line) {
  if (line.length() == 0 || line[0] != '{') {
    return;
  }

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, line);
  if (err) {
    sscmaJsonErrCount++;
    sscmaKptReason = "json_err";
    return;
  }

  int type = doc["type"] | -1;
  const char* name = doc["name"] | "";
  int code = doc["code"] | -1;

  if (type == 0) {
    if (strcmp(name, "MODEL") == 0 && sscmaState == SSCMA_WAIT_MODEL_ACK) {
      if (code == 0) {
        sscmaLastErr = 0;
        sscmaLastResult = true;
        setSscmaState(SSCMA_SEND_INVOKE, "send_invoke");
      } else {
        sscmaLastErr = code;
        sscmaLastResult = false;
        setSscmaState(SSCMA_BACKOFF, "model_err");
      }
      return;
    }
    if (strcmp(name, "INVOKE") == 0) {
      if (code == 0) {
        sscmaLastErr = 0;
        sscmaLastResult = true;
        sscmaLastEventMs = millis();
        setSscmaState(SSCMA_STREAMING, "streaming");
      } else {
        sscmaLastErr = code;
        sscmaLastResult = false;
        setSscmaState(SSCMA_BACKOFF, "invoke_cmd_err");
      }
      return;
    }
  }

  if (type == 1 && strcmp(name, "INVOKE") == 0) {
    sscmaLastEventMs = millis();
    sscmaLastInvokeMs = sscmaLastEventMs;
    sscmaInvokeAttempts++;

    if (code != 0) {
      sscmaLastErr = code;
      sscmaLastResult = false;
      sscmaStage = "invoke_err";
      return;
    }

    sscmaLastErr = 0;
    sscmaLastResult = true;
    sscmaInvokeOkCount++;
    if (sscmaState == SSCMA_STREAMING) {
      sscmaStage = "streaming_ok";
    }

    JsonObject data = doc["data"].as<JsonObject>();
    JsonArray perf = data["perf"].as<JsonArray>();
    if (!perf.isNull() && perf.size() >= 3) {
      sscmaPerf[0] = perf[0] | 0;
      sscmaPerf[1] = perf[1] | 0;
      sscmaPerf[2] = perf[2] | 0;
    }

    JsonArray resArr = data["resolution"].as<JsonArray>();
    if (!resArr.isNull() && resArr.size() >= 2) {
      int rw = resArr[0] | 240;
      int rh = resArr[1] | 240;
      if (rw > 0) sscmaRes[0] = rw;
      if (rh > 0) sscmaRes[1] = rh;
    }

    // boxes は空の場合もあるため必須にしない（存在する場合は最大 score の人物インデックスを選択）
    JsonArray boxes = data["boxes"].as<JsonArray>();
    sscmaLastBoxCount = boxes.isNull() ? 0 : static_cast<int>(boxes.size());

    int bestIdx = 0;
    int bestBoxScore = -1;
    if (!boxes.isNull()) {
      for (int i = 0; i < static_cast<int>(boxes.size()); i++) {
        JsonArray b = boxes[i].as<JsonArray>();
        int sc = (!b.isNull() && b.size() >= 5) ? (b[4] | 0) : 0;
        if (sc > bestBoxScore) {
          bestBoxScore = sc;
          bestIdx = i;
        }
      }
    }

    JsonArray allKpts = data["keypoints"].as<JsonArray>();
    sscmaLastKptPersonCount = allKpts.isNull() ? 0 : static_cast<int>(allKpts.size());
    if (allKpts.isNull() || allKpts.size() == 0) {
      sscmaEmptyKptCount++;
      sscmaKptReason = "empty_kpts";
      // 直前の有効キャッシュは保持し、0クリアしない
      return;
    }

    // boxes が空で複数人いる場合は keypoints[i][0][4] (内蔵 box score) から最大スコアの人物を選択
    if (bestBoxScore < 0 && allKpts.size() > 1) {
      for (int i = 0; i < static_cast<int>(allKpts.size()); i++) {
        JsonArray entry = allKpts[i].as<JsonArray>();
        if (!entry.isNull() && entry.size() >= 2 && entry[0].is<JsonArray>() && entry[1].is<JsonArray>()) {
          JsonArray kbox = entry[0].as<JsonArray>();
          int sc = (!kbox.isNull() && kbox.size() >= 5) ? (kbox[4] | 0) : 0;
          if (sc > bestBoxScore) {
            bestBoxScore = sc;
            bestIdx = i;
          }
        }
      }
    }

    if (bestIdx >= static_cast<int>(allKpts.size())) {
      bestIdx = 0;
    }
    JsonArray personEntry = allKpts[bestIdx].as<JsonArray>();
    if (personEntry.isNull() || personEntry.size() == 0) {
      sscmaEmptyKptCount++;
      sscmaKptReason = "empty_person_kpts";
      return;
    }

    // SSCMA Pose 標準形式: keypoints[i] = [ box[6], points[[x,y,score,id], ...] ]
    // フラット形式フォールバック: keypoints[i] = [ [x,y,score,id], ... ]
    JsonArray pointsArr;
    bool isBoxPointsPair = (personEntry.size() >= 2 && personEntry[1].is<JsonArray>());
    if (isBoxPointsPair) {
      JsonArray kptBox = personEntry[0].as<JsonArray>();
      if (!kptBox.isNull() && kptBox.size() >= 5 && bestBoxScore < 0) {
        bestBoxScore = kptBox[4] | 0;
      }
      pointsArr = personEntry[1].as<JsonArray>();
    } else {
      pointsArr = personEntry;
    }

    if (pointsArr.isNull() || pointsArr.size() == 0) {
      sscmaEmptyKptCount++;
      sscmaKptReason = "empty_points";
      return;
    }

    unsigned long now = millis();
    float resW = static_cast<float>(sscmaRes[0]);
    float resH = static_cast<float>(sscmaRes[1]);
    bool seen[17] = {false};
    int seenBestScore[17];
    for (int i = 0; i < 17; i++) seenBestScore[i] = -1;

    int rawCnt = 0;
    int maxKptScore = 0;

    for (size_t i = 0; i < pointsArr.size(); i++) {
      JsonArray kp = pointsArr[i].as<JsonArray>();
      if (kp.isNull() || kp.size() < 3) continue;

      int id = (kp.size() >= 4) ? (kp[3] | static_cast<int>(i)) : static_cast<int>(i);
      if (id < 0 || id >= 17) continue;

      float rawX = kp[0] | 0.0f;
      float rawY = kp[1] | 0.0f;
      int sc = kp[2] | 0;
      if (sc < 0) sc = 0;
      if (sc > 100) sc = 100;

      if (rawX < 0.0f) rawX = 0.0f;
      if (rawX > resW) rawX = resW;
      if (rawY < 0.0f) rawY = 0.0f;
      if (rawY > resH) rawY = resH;

      if (!seen[id]) {
        rawCnt++;
        seen[id] = true;
      }
      if (sc < seenBestScore[id]) {
        continue;
      }
      seenBestScore[id] = sc;
      if (sc > maxKptScore) maxKptScore = sc;

      kpts[id].score = sc;
      if (sc >= KPT_COUNT_MIN_SCORE) {
        kpts[id].x = rawX;
        kpts[id].y = rawY;
        kpts[id].nx = rawX / resW;
        kpts[id].ny = rawY / resH;
        kpts[id].cx = (rawX - resW * 0.5f) / (resW * 0.5f);
        kpts[id].cy = (resH * 0.5f - rawY) / (resH * 0.5f);
        kpts[id].valid = true;
        kpts[id].lastValidMs = now;
      } else if (now - kpts[id].lastValidMs > KPT_HOLD_MAX_MS) {
        kpts[id].valid = false;
      }

      if (sc >= KPT_BONE_MIN_SCORE) {
        kpts[id].boneValid = true;
        kpts[id].lastBoneValidMs = now;
      } else if (now - kpts[id].lastBoneValidMs > KPT_HOLD_MAX_MS) {
        kpts[id].boneValid = false;
      }
    }

    int validCnt = 0;
    int boneCnt = 0;
    for (int id = 0; id < 17; id++) {
      if (!seen[id]) {
        if (now - kpts[id].lastValidMs > KPT_HOLD_MAX_MS) {
          kpts[id].valid = false;
          kpts[id].score = 0;
        }
        if (now - kpts[id].lastBoneValidMs > KPT_HOLD_MAX_MS) {
          kpts[id].boneValid = false;
        }
      }
      if (kpts[id].valid) validCnt++;
      if (kpts[id].boneValid) boneCnt++;
    }

    sscmaRawKptCount = rawCnt;
    sscmaLastValidKptCount = validCnt;
    sscmaBoneKptCount = boneCnt;
    sscmaKptScoreMax = maxKptScore;
    sscmaLastPersonScore = (bestBoxScore >= 0) ? bestBoxScore : maxKptScore;

    bool hasMajorJoints = (kpts[5].valid && kpts[6].valid) ||
                          (kpts[11].valid && kpts[12].valid) ||
                          kpts[0].valid;
    bool poseOk = (validCnt > 0) && hasMajorJoints;

    if (rawCnt == 0) {
      sscmaKptReason = "parse_miss";
    } else if (validCnt == 0) {
      sscmaKptReason = "all_zero_score";
    } else if (!hasMajorJoints) {
      sscmaKptReason = "no_major_joints";
    } else if (boneCnt == 0) {
      sscmaKptReason = "low_bone_score";
    } else {
      sscmaKptReason = "ok";
      sscmaLastValidPoseMs = now;
    }

    static unsigned long lastKptDebugLogMs = 0;
    if ((validCnt == 0 || rawCnt <= 1) && (lastKptDebugLogMs == 0 || now - lastKptDebugLogMs >= 5000UL)) {
      lastKptDebugLogMs = now;
      String firstElem = "";
      String lastElem = "";
      serializeJson(pointsArr[0], firstElem);
      serializeJson(pointsArr[pointsArr.size() - 1], lastElem);
      String dbgJson = "{\"type\":\"kpt_debug\",\"pair\":" + String(isBoxPointsPair ? "true" : "false") +
                       ",\"pts_len\":" + String(pointsArr.size()) +
                       ",\"raw_cnt\":" + String(rawCnt) +
                       ",\"score_max\":" + String(maxKptScore) +
                       ",\"first\":" + (firstElem.length() ? firstElem : String("null")) +
                       ",\"last\":" + (lastElem.length() ? lastElem : String("null")) + "}";
      pushLog(dbgJson);
    }

    computeBonesFromKeypoints();
    sendPoseUdpFrame(validCnt, boneCnt, poseOk);
  }
}

void pumpSscmaI2cInput() {
  int avail = sscmaI2cAvailable();
  if (avail <= 0) {
    return;
  }
  sscmaLastRxByteMs = millis();

  size_t toRead = static_cast<size_t>(avail);
  if (toRead > SSCMA_I2C_READ_BUDGET_PER_LOOP) {
    toRead = SSCMA_I2C_READ_BUDGET_PER_LOOP;
  }

  uint8_t buf[SSCMA_I2C_CHUNK_BYTES];
  size_t readTotal = 0;
  while (readTotal < toRead) {
    size_t req = toRead - readTotal;
    if (req > SSCMA_I2C_CHUNK_BYTES) req = SSCMA_I2C_CHUNK_BYTES;
    int got = sscmaI2cReadChunk(buf, req);
    if (got <= 0) break;
    readTotal += static_cast<size_t>(got);

    for (int i = 0; i < got; i++) {
      char ch = static_cast<char>(buf[i]);
      if (ch == '\r') continue;
      if (ch == '\n') {
        handleSscmaJsonLine(sscmaRxBuf);
        sscmaRxBuf = "";
      } else if (sscmaRxBuf.length() < SSCMA_RX_LINE_MAX) {
        sscmaRxBuf += ch;
      } else {
        sscmaTruncErrCount++;
        sscmaKptReason = "trunc_err";
        sscmaRxBuf = "";
      }
    }
  }
}

void stepSscmaStateMachine() {
  unsigned long now = millis();
  if (now - sscmaLastI2cPollMs < SSCMA_I2C_POLL_MS) {
    return;
  }
  sscmaLastI2cPollMs = now;

  switch (sscmaState) {
    case SSCMA_WAIT_I2C: {
      uint8_t err = probeError(VISION_I2C_ADDR);
      lastI2cErr = err;
      scan0x62 = (err == 0);
      if (err == 0) {
        consecutiveI2cFailures = 0;
        setSscmaState(SSCMA_SEND_MODEL, "send_model");
      }
      break;
    }

    case SSCMA_SEND_MODEL: {
      sscmaBeginAttempts++;
      sscmaLastAttemptMs = now;
      if (sscmaI2cWriteCmd("AT+MODEL=1\r\n")) {
        setSscmaState(SSCMA_WAIT_MODEL_ACK, "wait_model_ack");
      } else {
        sscmaLastResult = false;
        sscmaLastErr = -1;
        setSscmaState(SSCMA_BACKOFF, "model_tx_err");
      }
      break;
    }

    case SSCMA_WAIT_MODEL_ACK: {
      pumpSscmaI2cInput();
      if (sscmaState == SSCMA_WAIT_MODEL_ACK && (now - sscmaStateChangedMs >= SSCMA_CMD_TIMEOUT_MS)) {
        sscmaLastResult = false;
        sscmaLastErr = CMD_ETIMEDOUT;
        setSscmaState(SSCMA_BACKOFF, "model_timeout");
      }
      break;
    }

    case SSCMA_SEND_INVOKE: {
      if (sscmaI2cWriteCmd("AT+INVOKE=-1,0,1\r\n")) {
        sscmaLastEventMs = now;
        sscmaLastRxByteMs = now;
        setSscmaState(SSCMA_STREAMING, "streaming");
      } else {
        sscmaLastResult = false;
        sscmaLastErr = -1;
        setSscmaState(SSCMA_BACKOFF, "invoke_tx_err");
      }
      break;
    }

    case SSCMA_STREAMING: {
      pumpSscmaI2cInput();
      unsigned long checkNow = millis();
      if ((checkNow >= sscmaLastEventMs && checkNow - sscmaLastEventMs >= SSCMA_STREAM_STALE_MS) &&
          (checkNow >= sscmaLastRxByteMs && checkNow - sscmaLastRxByteMs >= SSCMA_STREAM_STALE_MS)) {
        sscmaLastResult = false;
        sscmaLastErr = CMD_ETIMEDOUT;
        setSscmaState(SSCMA_BACKOFF, "stream_stale");
      }
      break;
    }

    case SSCMA_BACKOFF: {
      if (now - sscmaStateChangedMs >= SSCMA_BACKOFF_MS) {
        setSscmaState(SSCMA_WAIT_I2C, "wait_i2c");
      }
      break;
    }
  }
}

// ============================================================================
// WebServer / JSON API
// ============================================================================
String jsonEscape(const String& src) {
  String out;
  out.reserve(src.length() + 8);
  for (size_t i = 0; i < src.length(); i++) {
    char c = src[i];
    if (c == '\\') out += "\\\\";
    else if (c == '"') out += "\\\"";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else if (static_cast<unsigned char>(c) >= 0x20) out += c;
  }
  return out;
}

String buildStatusJson() {
  unsigned long uptimeMs = millis();
  unsigned long sinceRecoveryMs = (recoveryCount > 0) ? (uptimeMs - lastI2cRecoveryMs) : 0;
  bool sscmaActive = (sscmaState == SSCMA_STREAMING);

  String json = "{";
  json += "\"ip\":\"" + WiFi.localIP().toString() + "\"";
  json += ",\"ota_hostname\":\"" + String(OTA_HOSTNAME) + "\"";
  json += ",\"target_ip\":\"" + udpTargetIp.toString() + "\"";
  json += ",\"target_port\":" + String(udpTargetPort);
  json += ",\"poll_ms\":" + String(pollIntervalMs);
  json += ",\"seq\":" + String(frameSeq);
  json += ",\"i2c_0x62\":" + String(scan0x62 ? "true" : "false");
  json += ",\"last_i2c_err\":" + String(lastI2cErr);
  json += ",\"last_ok\":" + String(lastProbeOk ? "true" : "false");
  json += ",\"ok_streak\":" + String(consecutiveOkCount);
  json += ",\"sscma\":" + String(sscmaActive ? "true" : "false");
  json += ",\"sscma_compiled\":true";
  json += ",\"sscma_state\":\"" + String(sscmaStateName(sscmaState)) + "\"";
  json += ",\"sscma_stage\":\"" + sscmaStage + "\"";
  json += ",\"sscma_begin_attempts\":" + String(sscmaBeginAttempts);
  json += ",\"sscma_last_result\":" + String(sscmaLastResult ? "true" : "false");
  json += ",\"sscma_last_err\":" + String(sscmaLastErr);
  json += ",\"sscma_last_attempt_ms\":" + String(sscmaLastAttemptMs);
  json += ",\"sscma_invoke_attempts\":" + String(sscmaInvokeAttempts);
  json += ",\"sscma_invoke_ok_count\":" + String(sscmaInvokeOkCount);
  json += ",\"sscma_last_invoke_ms\":" + String(sscmaLastInvokeMs);
  json += ",\"sscma_perf\":[" + String(sscmaPerf[0]) + "," + String(sscmaPerf[1]) + "," + String(sscmaPerf[2]) + "]";
  bool kptStale = (sscmaLastValidPoseMs == 0) || (uptimeMs - sscmaLastValidPoseMs > POSE_STALE_MS) || !sscmaActive;
  json += ",\"sscma_boxes\":" + String(sscmaLastBoxCount);
  json += ",\"sscma_kpt_persons\":" + String(sscmaLastKptPersonCount);
  json += ",\"kpt_raw_cnt\":" + String(sscmaRawKptCount);
  json += ",\"sscma_valid_kpts\":" + String(sscmaLastValidKptCount);
  json += ",\"kpt_bone_cnt\":" + String(sscmaBoneKptCount);
  json += ",\"kpt_score_max\":" + String(sscmaKptScoreMax);
  json += ",\"sscma_person_score\":" + String(sscmaLastPersonScore);
  json += ",\"kpt_reason\":\"" + sscmaKptReason + "\"";
  json += ",\"kpt_stale\":" + String(kptStale ? "true" : "false");
  json += ",\"sscma_json_err\":" + String(sscmaJsonErrCount);
  json += ",\"sscma_trunc_err\":" + String(sscmaTruncErrCount);
  json += ",\"sscma_empty_kpts\":" + String(sscmaEmptyKptCount);
  json += ",\"pose_tx_cnt\":" + String(poseTxCount);
  json += ",\"i2c_hz\":" + String(i2cActiveClockHz);
  json += ",\"i2c_clock_hz\":" + String(i2cActiveClockHz);
  json += ",\"recovery_cnt\":" + String(recoveryCount);
  json += ",\"recovery_trigger\":\"" + lastRecoveryTrigger + "\"";
  json += ",\"since_recovery_ms\":" + String(sinceRecoveryMs);
#if VISION_IF_UART
  json += ",\"uart_enabled\":true";
  json += ",\"uart_rx_pin\":" + String(VISION_UART_RX_PIN);
  json += ",\"uart_tx_pin\":" + String(VISION_UART_TX_PIN);
  json += ",\"uart_baud\":" + String(VISION_UART_BAUD);
  json += ",\"uart_rx_bytes\":" + String(uartRxBytes);
  json += ",\"uart_line_count\":" + String(uartLineCount);
  json += ",\"uart_invoke_pass_cnt\":" + String(uartInvokePassCount);
  json += ",\"uart_person_score\":" + (uartHasPersonScore ? String(uartLastPersonScore, 3) : String("null"));
#else
  json += ",\"uart_enabled\":false";
#endif
  json += ",\"uptime_ms\":" + String(uptimeMs);
  json += ",\"log_count\":" + String(logCount);
  json += "}";
  return json;
}

void handleRoot() {
  static const char HTML_PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-S3 OTA &amp; Pose Monitor</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;max-width:860px;margin:24px auto;padding:0 16px;background:#0f172a;color:#e2e8f0}
  h1{font-size:1.3rem;margin-bottom:12px}
  h2{font-size:1.05rem;margin:0 0 10px;color:#93c5fd}
  .card{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:16px;margin-bottom:16px}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:10px}
  label{display:block;font-size:.85rem;color:#94a3b8;margin-bottom:4px}
  input{width:100%;box-sizing:border-box;padding:8px 10px;border-radius:6px;border:1px solid #475569;background:#0f172a;color:#f8fafc}
  button{margin-top:12px;padding:8px 16px;border:none;border-radius:6px;background:#3b82f6;color:#fff;font-weight:600;cursor:pointer}
  button:hover{background:#2563eb}
  .msg{margin-left:10px;font-size:.85rem;color:#4ade80}
  pre{background:#020617;border:1px solid #334155;border-radius:8px;padding:12px;overflow:auto;max-height:380px;font-size:.8rem;line-height:1.45}
  .links{font-size:.85rem;margin-bottom:12px}
  .links a{color:#60a5fa;margin-right:12px}
</style>
</head>
<body>
<h1>ESP32-S3 OTA &amp; Pose Telemetry</h1>
<div class="links">
  <a href="/api/status" target="_blank">/api/status</a>
  <a href="/api/logs" target="_blank">/api/logs</a>
</div>

<div class="card">
  <h2>UDP / ポーリング設定</h2>
  <form id="cfgForm">
    <div class="grid">
      <div><label for="target_ip">宛先 IP (target_ip)</label><input id="target_ip" name="target_ip" required></div>
      <div><label for="target_port">UDP ポート (target_port)</label><input id="target_port" name="target_port" type="number" min="1" max="65535" required></div>
      <div><label for="poll_ms">ポーリング間隔 ms (poll_ms)</label><input id="poll_ms" name="poll_ms" type="number" min="100" max="60000" required></div>
    </div>
    <button type="submit">保存して即時反映</button><span id="saveMsg" class="msg"></span>
  </form>
</div>

<div class="card">
  <h2>ステータス</h2>
  <pre id="statusBox">loading...</pre>
</div>

<div class="card">
  <h2>直近ログ（最大64件・新しい順）</h2>
  <pre id="logsBox">loading...</pre>
</div>

<script>
async function loadStatus(fillForm) {
  const r = await fetch('/api/status');
  const d = await r.json();
  document.getElementById('statusBox').textContent = JSON.stringify(d, null, 2);
  if (fillForm) {
    document.getElementById('target_ip').value = d.target_ip;
    document.getElementById('target_port').value = d.target_port;
    document.getElementById('poll_ms').value = d.poll_ms;
  }
}
async function loadLogs() {
  const r = await fetch('/api/logs');
  const d = await r.json();
  const lines = (d.logs || []).slice().reverse().map(x => JSON.stringify(x));
  document.getElementById('logsBox').textContent = lines.join('\n') || '(empty)';
}
document.getElementById('cfgForm').addEventListener('submit', async (e) => {
  e.preventDefault();
  const body = new URLSearchParams(new FormData(e.target));
  const msg = document.getElementById('saveMsg');
  msg.textContent = '保存中...';
  const r = await fetch('/api/config', { method: 'POST', body });
  const d = await r.json();
  msg.style.color = r.ok ? '#4ade80' : '#f87171';
  msg.textContent = r.ok ? '保存しました' : (d.error || 'エラー');
  loadStatus(false);
});
loadStatus(true);
loadLogs();
setInterval(() => { loadStatus(false); loadLogs(); }, 2000);
</script>
</body>
</html>)rawliteral";

  server.send(200, "text/html; charset=utf-8", HTML_PAGE);
}

void handleApiStatus() {
  server.send(200, "application/json; charset=utf-8", buildStatusJson());
}

void handleApiLogs() {
  String json = "{\"count\":" + String(logCount) + ",\"logs\":[";
  size_t startIdx = (logCount < LOG_RING_SIZE) ? 0 : logHead;
  for (size_t i = 0; i < logCount; i++) {
    if (i > 0) json += ",";
    size_t idx = (startIdx + i) % LOG_RING_SIZE;
    json += logRing[idx];
  }
  json += "]}";
  server.send(200, "application/json; charset=utf-8", json);
}

bool extractJsonField(const String& body, const char* key, String& outVal) {
  String pattern = String("\"") + key + "\"";
  int kpos = body.indexOf(pattern);
  if (kpos < 0) return false;
  int colon = body.indexOf(':', kpos + pattern.length());
  if (colon < 0) return false;
  int p = colon + 1;
  while (p < static_cast<int>(body.length()) && (body[p] == ' ' || body[p] == '\t')) p++;
  if (p >= static_cast<int>(body.length())) return false;
  if (body[p] == '"') {
    int endq = body.indexOf('"', p + 1);
    if (endq < 0) return false;
    outVal = body.substring(p + 1, endq);
    return true;
  }
  int endn = p;
  while (endn < static_cast<int>(body.length()) && body[endn] != ',' && body[endn] != '}' && body[endn] != ' ') {
    endn++;
  }
  outVal = body.substring(p, endn);
  return outVal.length() > 0;
}

void handleApiConfig() {
  String ipStr = server.hasArg("target_ip") ? server.arg("target_ip") : "";
  String portStr = server.hasArg("target_port") ? server.arg("target_port") : "";
  String pollStr = server.hasArg("poll_ms") ? server.arg("poll_ms") : "";

  if (server.hasArg("plain")) {
    const String& body = server.arg("plain");
    if (ipStr.length() == 0) extractJsonField(body, "target_ip", ipStr);
    if (portStr.length() == 0) extractJsonField(body, "target_port", portStr);
    if (pollStr.length() == 0) extractJsonField(body, "poll_ms", pollStr);
  }

  if (ipStr.length() > 0) {
    IPAddress parsed;
    if (!parsed.fromString(ipStr)) {
      server.send(400, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"invalid target_ip\"}");
      return;
    }
    udpTargetIp = parsed;
  }

  if (portStr.length() > 0) {
    long p = portStr.toInt();
    if (p < 1 || p > 65535) {
      server.send(400, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"invalid target_port\"}");
      return;
    }
    udpTargetPort = static_cast<uint16_t>(p);
  }

  if (pollStr.length() > 0) {
    long ms = pollStr.toInt();
    if (ms < static_cast<long>(MIN_POLL_MS) || ms > static_cast<long>(MAX_POLL_MS)) {
      server.send(400, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"invalid poll_ms (100-60000)\"}");
      return;
    }
    pollIntervalMs = static_cast<unsigned long>(ms);
  }

  saveConfig();

  String res = "{\"ok\":true,\"target_ip\":\"" + udpTargetIp.toString() +
               "\",\"target_port\":" + String(udpTargetPort) +
               ",\"poll_ms\":" + String(pollIntervalMs) + "}";
  server.send(200, "application/json; charset=utf-8", res);
}

void setupWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleApiStatus);
  server.on("/api/logs", HTTP_GET, handleApiLogs);
  server.on("/api/config", HTTP_POST, handleApiConfig);
  server.begin();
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

#if VISION_IF_UART
bool extractFloatAfterToken(const String& line, const char* token, float& outVal) {
  String lowerLine = line;
  lowerLine.toLowerCase();
  String lowerToken = token;
  lowerToken.toLowerCase();

  int idx = lowerLine.indexOf(lowerToken);
  if (idx < 0) return false;

  int p = idx + lowerToken.length();
  int len = static_cast<int>(line.length());
  while (p < len && (line[p] == ' ' || line[p] == '\t' || line[p] == ':' || line[p] == '=' || line[p] == '"')) {
    p++;
  }
  if (p >= len) return false;

  const char* startPtr = line.c_str() + p;
  char* endPtr = nullptr;
  float val = strtof(startPtr, &endPtr);
  if (endPtr == startPtr) return false;

  outVal = val;
  return true;
}

void parseVisionUartLine(const String& line) {
  if (line.length() == 0) return;

  uartLineCount++;
  uartLastLine = (line.length() > 160) ? line.substring(0, 160) : line;

  String lowerLine = line;
  lowerLine.toLowerCase();

  bool matchedEvent = false;
  if (lowerLine.indexOf("invoke pass") >= 0 || lowerLine.indexOf("invoke_pass") >= 0) {
    uartInvokePassCount++;
    uartLastInvokePassMs = millis();
    matchedEvent = true;
  }

  float score = 0.0f;
  if (extractFloatAfterToken(line, "person_score", score)) {
    uartHasPersonScore = true;
    uartLastPersonScore = score;
    uartPersonScoreCount++;
    matchedEvent = true;
  }

  unsigned long now = millis();
  if (matchedEvent && (uartLastLogMs == 0 || now - uartLastLogMs >= VISION_UART_LOG_INTERVAL_MS)) {
    uartLastLogMs = now;
    String uartJson = "{\"type\":\"uart_rx\",\"line_no\":" + String(uartLineCount) +
                      ",\"rx_bytes\":" + String(uartRxBytes) +
                      ",\"invoke_pass_cnt\":" + String(uartInvokePassCount) +
                      ",\"person_score\":" + (uartHasPersonScore ? String(uartLastPersonScore, 3) : String("null")) +
                      ",\"raw\":\"" + jsonEscape(uartLastLine) + "\"}";
    pushLog(uartJson);
  }
}

void setupVisionUart() {
  uartLineBuf.reserve(VISION_UART_LINE_MAX);
  Serial1.setRxBufferSize(VISION_UART_RX_BUF_SIZE);
  Serial1.begin(VISION_UART_BAUD, SERIAL_8N1, VISION_UART_RX_PIN, VISION_UART_TX_PIN);
}

void pollVisionUart() {
  size_t processed = 0;
  while (Serial1.available() > 0 && processed < VISION_UART_MAX_BYTES_PER_LOOP) {
    int c = Serial1.read();
    if (c < 0) break;

    processed++;
    uartRxBytes++;
    uartLastRxMs = millis();

    char ch = static_cast<char>(c);
    if (ch == '\r') continue;
    if (ch == '\n') {
      parseVisionUartLine(uartLineBuf);
      uartLineBuf = "";
      continue;
    }
    if (uartLineBuf.length() < VISION_UART_LINE_MAX) {
      uartLineBuf += ch;
    } else {
      uartDropCount++;
      uartLineBuf = "";
    }
  }
}
#endif

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  initPoseBuffers();
  loadConfig();
  initI2cBus();
#if VISION_IF_UART
  setupVisionUart();
#endif
  setupWiFi();
  setupOTA();
  setupWebServer();

  visionReady = waitForVisionReady(5000UL);
  scan0x62 = visionReady;
  if (visionReady) {
    setSscmaState(SSCMA_SEND_MODEL, "send_model");
  } else {
    setSscmaState(SSCMA_WAIT_I2C, "wait_i2c");
  }

  String bootJson = String("{\"type\":\"boot\",\"ip\":\"") + WiFi.localIP().toString() +
                    "\",\"target_ip\":\"" + udpTargetIp.toString() +
                    "\",\"target_port\":" + String(udpTargetPort) +
                    ",\"poll_ms\":" + String(pollIntervalMs) +
                    ",\"i2c_0x62\":" + (visionReady ? "true" : "false") +
                    ",\"sscma_state\":\"" + String(sscmaStateName(sscmaState)) + "\"" +
                    ",\"i2c_clock_hz\":" + String(i2cActiveClockHz) +
                    ",\"uart_enabled\":" + String(VISION_IF_UART ? "true" : "false") + "}";
  sendUdpJson(bootJson);
}

void loop() {
  ArduinoOTA.handle();
  server.handleClient();
#if VISION_IF_UART
  pollVisionUart();
#endif

  if (WiFi.status() != WL_CONNECTED) {
    unsigned long now = millis();
    if (now - lastWifiRetryMs >= WIFI_RETRY_INTERVAL_MS) {
      lastWifiRetryMs = now;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }

  stepSscmaStateMachine();

  unsigned long now = millis();
  if (now - lastPollMs >= pollIntervalMs) {
    lastPollMs = now;
    frameSeq++;

    if (frameSeq % 10 == 0) {
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    }

    bool recovered = false;
    if (sscmaState == SSCMA_WAIT_I2C && !scan0x62) {
      if (consecutiveI2cFailures < 255) consecutiveI2cFailures++;
      if (consecutiveI2cFailures >= I2C_FAIL_THRESHOLD) {
        if (recoverI2cBus("probe")) {
          recovered = true;
        }
        consecutiveI2cFailures = 0;
      }
    } else if (lastI2cErr != 0) {
      if (consecutiveI2cFailures < 255) consecutiveI2cFailures++;
      if (consecutiveI2cFailures >= I2C_FAIL_THRESHOLD) {
        if (recoverI2cBus("stream")) {
          recovered = true;
        }
        consecutiveI2cFailures = 0;
      }
    } else {
      consecutiveI2cFailures = 0;
    }

    bool sscmaActive = (sscmaState == SSCMA_STREAMING);
    bool ok = scan0x62 && (lastI2cErr == 0);
    lastProbeOk = ok;
    if (ok) {
      consecutiveOkCount++;
      visionReady = true;
    } else {
      consecutiveOkCount = 0;
      visionReady = false;
    }

    unsigned long uptimeMs = now;
    unsigned long sinceRecoveryMs = (recoveryCount > 0) ? (uptimeMs - lastI2cRecoveryMs) : 0;

    i2cActiveClockHz = Wire.getClock();
    bool kptStale = (sscmaLastValidPoseMs == 0) || (uptimeMs - sscmaLastValidPoseMs > POSE_STALE_MS) || !sscmaActive;
    String json = "{\"type\":\"vision_probe\",\"seq\":" + String(frameSeq) +
                  ",\"i2c_hz\":" + String(i2cActiveClockHz) +
                  ",\"i2c_err\":" + String(lastI2cErr) +
                  ",\"ok\":" + (ok ? "true" : "false") +
                  ",\"ok_streak\":" + String(consecutiveOkCount) +
                  ",\"addr\":\"0x62\"" +
                  ",\"i2c_0x62\":" + (scan0x62 ? "true" : "false") +
                  ",\"sscma\":" + (sscmaActive ? "true" : "false") +
                  ",\"sscma_state\":\"" + String(sscmaStateName(sscmaState)) + "\"" +
                  ",\"sscma_stage\":\"" + sscmaStage + "\"" +
                  ",\"sscma_last_err\":" + String(sscmaLastErr) +
                  ",\"sscma_invoke_attempts\":" + String(sscmaInvokeAttempts) +
                  ",\"sscma_invoke_ok_count\":" + String(sscmaInvokeOkCount) +
                  ",\"sscma_perf\":[" + String(sscmaPerf[0]) + "," + String(sscmaPerf[1]) + "," + String(sscmaPerf[2]) + "]" +
                  ",\"sscma_boxes\":" + String(sscmaLastBoxCount) +
                  ",\"sscma_kpt_persons\":" + String(sscmaLastKptPersonCount) +
                  ",\"kpt_raw_cnt\":" + String(sscmaRawKptCount) +
                  ",\"sscma_valid_kpts\":" + String(sscmaLastValidKptCount) +
                  ",\"kpt_bone_cnt\":" + String(sscmaBoneKptCount) +
                  ",\"kpt_score_max\":" + String(sscmaKptScoreMax) +
                  ",\"sscma_person_score\":" + String(sscmaLastPersonScore) +
                  ",\"kpt_reason\":\"" + sscmaKptReason + "\"" +
                  ",\"kpt_stale\":" + String(kptStale ? "true" : "false") +
                  ",\"sscma_json_err\":" + String(sscmaJsonErrCount) +
                  ",\"sscma_trunc_err\":" + String(sscmaTruncErrCount) +
                  ",\"pose_tx_cnt\":" + String(poseTxCount) +
                  ",\"recovered\":" + (recovered ? "true" : "false") +
                  ",\"recovery_cnt\":" + String(recoveryCount) +
                  ",\"recovery_trigger\":\"" + lastRecoveryTrigger + "\"" +
                  ",\"since_recovery_ms\":" + String(sinceRecoveryMs) +
                  ",\"uptime_ms\":" + String(uptimeMs) +
                  ",\"led\":" + (ledState ? "1" : "0") + "}";

    sendUdpJson(json);
  }
}
