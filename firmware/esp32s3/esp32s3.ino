#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <Wire.h>
#include <WebServer.h>
#include <Preferences.h>

// Seeed_Arduino_SSCMA を無条件で有効化（未配置時はサイレントに disabled へ落とさずコンパイルエラーにする）
#define USE_SSCMA_LIBRARY 1
#include <Seeed_Arduino_SSCMA.h>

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

// UART 受信テスト有効化フラグ: 1 = Serial1 (921600 8N1) で同時受信テスト, 0 = 無効
#ifndef VISION_IF_UART
#define VISION_IF_UART 1
#endif

constexpr int I2C_SDA_PIN = 8;
constexpr int I2C_SCL_PIN = 9;
constexpr uint8_t VISION_I2C_ADDR = 0x62;
constexpr uint32_t I2C_CLOCK_HZ = 100000UL;
constexpr uint16_t I2C_TIMEOUT_MS = 1000;
constexpr bool ENABLE_FULL_I2C_SCAN = false;

// GPIO8/9 (I2C), GPIO43/44 (UART0/Serial), GPIO19/20 (USB), GPIO26-37 (Flash/PSRAM), GPIO0/3/45/46 (Strapping) を回避
constexpr int VISION_UART_RX_PIN = 18; // ESP32-S3 RX1 <- Grove Vision AI V2 TX
constexpr int VISION_UART_TX_PIN = 17; // ESP32-S3 TX1 -> Grove Vision AI V2 RX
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
constexpr unsigned long SSCMA_BEGIN_COOLDOWN_MS = 10000UL;
constexpr uint8_t SSCMA_RETRY_OK_STREAK = 3;
constexpr unsigned long SSCMA_POST_BEGIN_WAIT_MS = 800UL;
constexpr unsigned long SSCMA_INVOKE_MIN_COOLDOWN_MS = 1000UL;
constexpr unsigned long SSCMA_INVOKE_MAX_BACKOFF_MS = 8000UL;
constexpr uint8_t SSCMA_INVOKE_RECOVERY_THRESHOLD = 10;

constexpr size_t LOG_RING_SIZE = 64;
constexpr const char* PREF_NAMESPACE = "ota_cfg";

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
uint8_t consecutiveI2cOkForSscma = 0;
uint8_t consecutiveInvokeFailures = 0;
uint8_t lastI2cErr = 0;
bool lastProbeOk = false;
bool ledState = false;
bool visionReady = false;
bool scan0x28 = false;
bool scan0x62 = false;
bool scan0x79 = false;

unsigned long sscmaBeginAttempts = 0;
bool sscmaLastResult = false;
int sscmaLastErr = 0;
String sscmaStage = USE_SSCMA_LIBRARY ? "not_started" : "disabled";
unsigned long sscmaLastAttemptMs = 0;
unsigned long sscmaBeginElapsedMs = 0;
String sscmaRetryReason = "none";
uint8_t sscmaDiagTxErr = 255;
int sscmaDiagAvailGot = 0;
int sscmaDiagAvailVal = -1;
String sscmaDiagRawHex = "";
uint32_t i2cActiveClockHz = I2C_CLOCK_HZ;
unsigned long sscmaReadyAtMs = 0;
unsigned long sscmaInvokeAttempts = 0;
unsigned long sscmaInvokeOkCount = 0;
unsigned long sscmaLastInvokeMs = 0;
unsigned long sscmaInvokeBackoffMs = SSCMA_INVOKE_MIN_COOLDOWN_MS;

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

#if USE_SSCMA_LIBRARY
SSCMA AI;
bool sscmaInitialized = false;
#else
bool sscmaInitialized = false;
#endif

void pushLog(const String& entry) {
  logRing[logHead] = entry;
  logHead = (logHead + 1) % LOG_RING_SIZE;
  if (logCount < LOG_RING_SIZE) {
    logCount++;
  }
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
}

// SDA が Low に張り付いたスレーブを解放するため SCL に最大9クロック送出し、Wire を再初期化する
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
  consecutiveInvokeFailures = 0;
#endif
  return true;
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
  pushLog(json);
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  udp.beginPacket(udpTargetIp, udpTargetPort);
  udp.print(json);
  udp.endPacket();
}

const char* sscmaErrName(int err) {
  switch (err) {
    case CMD_OK: return "CMD_OK";
    case CMD_AGAIN: return "CMD_AGAIN";
    case CMD_ELOG: return "CMD_ELOG";
    case CMD_ETIMEDOUT: return "CMD_ETIMEDOUT";
    case CMD_EIO: return "CMD_EIO";
    case CMD_EINVAL: return "CMD_EINVAL";
    case CMD_ENOMEM: return "CMD_ENOMEM";
    case CMD_EBUSY: return "CMD_EBUSY";
    case CMD_ENOTSUP: return "CMD_ENOTSUP";
    case CMD_EPERM: return "CMD_EPERM";
    case CMD_EUNKNOWN: return "CMD_EUNKNOWN";
    case -1: return "BEGIN_FAILED";
    case -2: return "DISABLED";
    default: return "UNKNOWN";
  }
}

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
  bool sscmaActive = (USE_SSCMA_LIBRARY && sscmaInitialized);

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
  json += ",\"sscma_compiled\":" + String(USE_SSCMA_LIBRARY ? "true" : "false");
  json += ",\"sscma_init\":" + String(sscmaInitialized ? "true" : "false");
  json += ",\"sscma_begin_attempts\":" + String(sscmaBeginAttempts);
  json += ",\"sscma_last_result\":" + String(sscmaLastResult ? "true" : "false");
  json += ",\"sscma_last_err\":" + String(sscmaLastErr);
  json += ",\"sscma_last_err_name\":\"" + String(sscmaErrName(sscmaLastErr)) + "\"";
  json += ",\"sscma_stage\":\"" + sscmaStage + "\"";
  json += ",\"sscma_last_attempt_ms\":" + String(sscmaLastAttemptMs);
  json += ",\"sscma_begin_elapsed_ms\":" + String(sscmaBeginElapsedMs);
  json += ",\"sscma_retry_reason\":\"" + sscmaRetryReason + "\"";
  json += ",\"i2c_clock_hz\":" + String(i2cActiveClockHz);
  json += ",\"sscma_tx_err\":" + String(sscmaDiagTxErr);
  json += ",\"sscma_avail_got\":" + String(sscmaDiagAvailGot);
  json += ",\"sscma_avail_val\":" + String(sscmaDiagAvailVal);
  json += ",\"sscma_avail_raw\":\"" + sscmaDiagRawHex + "\"";
  json += ",\"sscma_invoke_attempts\":" + String(sscmaInvokeAttempts);
  json += ",\"sscma_invoke_ok_count\":" + String(sscmaInvokeOkCount);
  json += ",\"sscma_last_invoke_ms\":" + String(sscmaLastInvokeMs);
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
  json += ",\"uart_drop_count\":" + String(uartDropCount);
  json += ",\"uart_last_rx_ms\":" + String(uartLastRxMs);
  json += ",\"uart_invoke_pass_cnt\":" + String(uartInvokePassCount);
  json += ",\"uart_last_invoke_pass_ms\":" + String(uartLastInvokePassMs);
  json += ",\"uart_person_score\":" + (uartHasPersonScore ? String(uartLastPersonScore, 3) : String("null"));
  json += ",\"uart_person_score_cnt\":" + String(uartPersonScoreCount);
  json += ",\"uart_last_line\":\"" + jsonEscape(uartLastLine) + "\"";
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
<title>ESP32-S3 OTA &amp; I2C Monitor</title>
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
<h1>ESP32-S3 OTA &amp; I2C Telemetry</h1>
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

void probeSscmaTransport() {
  uint8_t cmd[6] = {0x10, 0x03, 0x00, 0x00, 0x00, 0x00}; // FEATURE_TRANSPORT + CMD_AVAILABLE
  Wire.beginTransmission(VISION_I2C_ADDR);
  Wire.write(cmd, sizeof(cmd));
  sscmaDiagTxErr = Wire.endTransmission(true);
  sscmaDiagAvailGot = 0;
  sscmaDiagAvailVal = -1;
  sscmaDiagRawHex = "";
  if (sscmaDiagTxErr == 0) {
    delay(4);
    uint8_t buf[2] = {0, 0};
    int got = Wire.requestFrom(VISION_I2C_ADDR, static_cast<uint8_t>(2));
    while (Wire.available() && sscmaDiagAvailGot < 2) {
      buf[sscmaDiagAvailGot++] = static_cast<uint8_t>(Wire.read());
    }
    if (sscmaDiagAvailGot > 0) {
      sscmaDiagAvailVal = (static_cast<int>(buf[0]) << 8) | buf[1];
      char hexBuf[8];
      snprintf(hexBuf, sizeof(hexBuf), "%02X%02X", buf[0], buf[1]);
      sscmaDiagRawHex = hexBuf;
    } else if (got == 0) {
      sscmaDiagRawHex = "empty";
    }
  }
  i2cActiveClockHz = Wire.getClock();
}

bool tryInitSscma(const char* reason, bool bypassCooldown = false) {
#if USE_SSCMA_LIBRARY
  unsigned long now = millis();
  if (!bypassCooldown && sscmaBeginAttempts > 0 && (now - sscmaLastAttemptMs < SSCMA_BEGIN_COOLDOWN_MS)) {
    return false;
  }

  sscmaBeginAttempts++;
  sscmaLastAttemptMs = now;
  sscmaRetryReason = reason;
  sscmaStage = "begin";

  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  probeSscmaTransport();

  unsigned long beginStart = millis();
  bool res = AI.begin(&Wire, -1, VISION_I2C_ADDR, 4, I2C_CLOCK_HZ);
  sscmaBeginElapsedMs = millis() - beginStart;

  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  i2cActiveClockHz = Wire.getClock();

  sscmaInitialized = res;
  sscmaLastResult = res;
  if (res) {
    sscmaLastErr = 0;
    sscmaStage = "ready";
    sscmaReadyAtMs = millis();
    sscmaInvokeBackoffMs = SSCMA_INVOKE_MIN_COOLDOWN_MS;
    consecutiveInvokeFailures = 0;
  } else {
    sscmaLastErr = -1;
    sscmaStage = "begin_failed";
    probeSscmaTransport();
  }

  String diagJson = "{\"type\":\"sscma_diag\",\"attempt\":" + String(sscmaBeginAttempts) +
                    ",\"reason\":\"" + sscmaRetryReason + "\"" +
                    ",\"ok\":" + (res ? "true" : "false") +
                    ",\"stage\":\"" + sscmaStage + "\"" +
                    ",\"elapsed_ms\":" + String(sscmaBeginElapsedMs) +
                    ",\"i2c_clock_hz\":" + String(i2cActiveClockHz) +
                    ",\"tx_err\":" + String(sscmaDiagTxErr) +
                    ",\"avail_got\":" + String(sscmaDiagAvailGot) +
                    ",\"avail_val\":" + String(sscmaDiagAvailVal) +
                    ",\"avail_raw\":\"" + sscmaDiagRawHex + "\"}";
  pushLog(diagJson);
  return res;
#else
  sscmaStage = "disabled";
  sscmaLastResult = false;
  sscmaLastErr = -2;
  return false;
#endif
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

  // TODO(17-keypoint parser): 別タブで確定した 17点キーポイント書式が入り次第、
  // ここでキーポイント配列をパースして VMC-BornViewer- 向け JSON を生成し、
  // sendUdpJson(...) で udpTargetIp:udpTargetPort (39540) へ送信する。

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
    if (ch == '\r') {
      continue;
    }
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

  loadConfig();
  initI2cBus();
#if VISION_IF_UART
  setupVisionUart();
#endif
  setupWiFi();
  setupOTA();
  setupWebServer();

  visionReady = waitForVisionReady(8000UL);
  updateI2cScan();

#if USE_SSCMA_LIBRARY
  if (visionReady) {
    tryInitSscma("boot", true);
  } else {
    sscmaStage = "waiting_0x62";
  }
#endif

  bool sscmaActive = (USE_SSCMA_LIBRARY && sscmaInitialized);
  String bootJson = String("{\"type\":\"boot\",\"ip\":\"") + WiFi.localIP().toString() +
                    "\",\"target_ip\":\"" + udpTargetIp.toString() +
                    "\",\"target_port\":" + String(udpTargetPort) +
                    ",\"poll_ms\":" + String(pollIntervalMs) +
                    ",\"i2c_0x62\":" + (visionReady ? "true" : "false") +
                    ",\"sscma\":" + (sscmaActive ? "true" : "false") +
                    ",\"sscma_stage\":\"" + sscmaStage + "\"" +
                    ",\"sscma_last_err\":" + String(sscmaLastErr) +
                    ",\"sscma_begin_elapsed_ms\":" + String(sscmaBeginElapsedMs) +
                    ",\"i2c_clock_hz\":" + String(i2cActiveClockHz) +
#if VISION_IF_UART
                    ",\"uart_enabled\":true,\"uart_rx_pin\":" + String(VISION_UART_RX_PIN) +
                    ",\"uart_tx_pin\":" + String(VISION_UART_TX_PIN) +
                    ",\"uart_baud\":" + String(VISION_UART_BAUD) +
#endif
                    "}";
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

  unsigned long now = millis();
  if (now - lastPollMs >= pollIntervalMs) {
    lastPollMs = now;
    frameSeq++;

    if (frameSeq % 10 == 0) {
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    }

    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    uint8_t i2cErr = probeError(VISION_I2C_ADDR);
    lastI2cErr = i2cErr;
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
      consecutiveI2cFailures = 0;
      if (consecutiveI2cOkForSscma < 255) {
        consecutiveI2cOkForSscma++;
      }
      if (!sscmaInitialized && consecutiveI2cOkForSscma >= SSCMA_RETRY_OK_STREAK) {
        tryInitSscma(sscmaBeginAttempts == 0 ? "ok_streak" : "cooldown_retry", false);
      }

      if (sscmaInitialized) {
        bool postBeginReady = (now - sscmaReadyAtMs >= SSCMA_POST_BEGIN_WAIT_MS);
        bool backoffReady = (sscmaLastInvokeMs == 0) || (now - sscmaLastInvokeMs >= sscmaInvokeBackoffMs);

        if (postBeginReady && backoffReady) {
          sscmaInvokeAttempts++;
          sscmaLastInvokeMs = now;
          int invokeRet = AI.invoke(1, false, false);
          if (invokeRet == CMD_OK) {
            ok = true;
            sscmaInvokeOkCount++;
            consecutiveInvokeFailures = 0;
            sscmaInvokeBackoffMs = SSCMA_INVOKE_MIN_COOLDOWN_MS;
            sscmaLastResult = true;
            sscmaLastErr = 0;
            sscmaStage = "invoke_ok";
            boxesCount = AI.boxes().size();
            classesCount = AI.classes().size();
            keypointsCount = AI.keypoints().size();
          } else {
            ok = false;
            if (consecutiveInvokeFailures < 255) {
              consecutiveInvokeFailures++;
            }
            if (sscmaInvokeBackoffMs < SSCMA_INVOKE_MAX_BACKOFF_MS) {
              unsigned long nextBackoff = sscmaInvokeBackoffMs * 2UL;
              sscmaInvokeBackoffMs = (nextBackoff > SSCMA_INVOKE_MAX_BACKOFF_MS) ? SSCMA_INVOKE_MAX_BACKOFF_MS : nextBackoff;
            }
            sscmaLastResult = false;
            sscmaLastErr = invokeRet;
            sscmaStage = "invoke_err";
            if (consecutiveInvokeFailures >= SSCMA_INVOKE_RECOVERY_THRESHOLD) {
              if (recoverI2cBus("invoke")) {
                recovered = true;
                consecutiveI2cOkForSscma = 0;
              }
              consecutiveInvokeFailures = 0;
            }
          }
        } else {
          // begin 後の安定待ちまたは invoke バックオフ中は I2C 疎通のみ維持
          ok = true;
        }
      } else {
        ok = true;
      }
    } else {
      consecutiveI2cOkForSscma = 0;
      if (consecutiveI2cFailures < 255) {
        consecutiveI2cFailures++;
      }
      if (consecutiveI2cFailures >= I2C_FAIL_THRESHOLD) {
        if (recoverI2cBus("probe")) {
          recovered = true;
        }
        consecutiveI2cFailures = 0;
      }
    }
#else
    ok = (i2cErr == 0);
    if (i2cErr != 0) {
      if (consecutiveI2cFailures < 255) {
        consecutiveI2cFailures++;
      }
      if (consecutiveI2cFailures >= I2C_FAIL_THRESHOLD) {
        if (recoverI2cBus("probe")) {
          recovered = true;
        }
        consecutiveI2cFailures = 0;
      }
    } else {
      consecutiveI2cFailures = 0;
    }
#endif

    lastProbeOk = ok;

    if (i2cErr != 0 || !ok) {
      consecutiveOkCount = 0;
      visionReady = false;
    } else {
      consecutiveOkCount++;
      visionReady = true;
    }

    unsigned long uptimeMs = millis();
    unsigned long sinceRecoveryMs = (recoveryCount > 0) ? (uptimeMs - lastI2cRecoveryMs) : 0;
    bool sscmaActive = (USE_SSCMA_LIBRARY && sscmaInitialized);

    String json = "{\"type\":\"vision_probe\",\"seq\":" + String(frameSeq) +
                  ",\"i2c_err\":" + String(i2cErr) +
                  ",\"ok\":" + (ok ? "true" : "false") +
                  ",\"ok_streak\":" + String(consecutiveOkCount) +
                  ",\"addr\":\"0x62\"" +
                  ",\"i2c_0x62\":" + (scan0x62 ? "true" : "false") +
                  ",\"sscma\":" + (sscmaActive ? "true" : "false") +
                  ",\"sscma_stage\":\"" + sscmaStage + "\"" +
                  ",\"sscma_last_err\":" + String(sscmaLastErr) +
                  ",\"sscma_last_err_name\":\"" + String(sscmaErrName(sscmaLastErr)) + "\"" +
                  ",\"sscma_invoke_attempts\":" + String(sscmaInvokeAttempts) +
                  ",\"sscma_invoke_ok_count\":" + String(sscmaInvokeOkCount) +
                  ",\"sscma_last_invoke_ms\":" + String(sscmaLastInvokeMs);

#if USE_SSCMA_LIBRARY
    if (sscmaActive) {
      json += ",\"boxes\":" + String(boxesCount) +
              ",\"classes\":" + String(classesCount) +
              ",\"keypoints\":" + String(keypointsCount);
    }
#endif

#if VISION_IF_UART
    json += ",\"uart_rx_bytes\":" + String(uartRxBytes) +
            ",\"uart_line_count\":" + String(uartLineCount) +
            ",\"uart_invoke_pass_cnt\":" + String(uartInvokePassCount) +
            ",\"uart_person_score\":" + (uartHasPersonScore ? String(uartLastPersonScore, 3) : String("null"));
#endif

    json += ",\"recovered\":" + String(recovered ? "true" : "false") +
            ",\"recovery_cnt\":" + String(recoveryCount) +
            ",\"recovery_trigger\":\"" + lastRecoveryTrigger + "\"" +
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
