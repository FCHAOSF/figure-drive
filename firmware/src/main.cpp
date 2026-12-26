// FigureDrive G1-05 固件入口：Wi-Fi + Web API + 两轴运动调度
#include <Arduino.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>

#include "axis.h"
#include "config.h"
#include "sequencer.h"
#include "webui.h"

Axis axes[2];
Sequencer seq;
WebServer server(80);
Preferences prefs;

static bool g_estop = false;   // 急停锁存
static bool g_manual = false;  // true = 手动/跟随模式，序列器输出被屏蔽
static bool g_follow = false;  // 跟随模式下上位机断流检测
static bool g_homed = false;
static bool g_homeReq = false;
static uint32_t g_homeStartMs = 0;
static uint32_t g_bootMs = 0;
static uint32_t g_lastCmdMs = 0;
static uint32_t g_lastLoopMs = 0;
static bool g_netSta = false;

// ---------------------------------------------------------------- 工具
static bool parseFloatArg(const char *key, float &out) {
  if (!server.hasArg(key)) return false;
  const String v = server.arg(key);
  if (v.length() == 0) return false;
  out = v.toFloat();
  return !isnan(out) && isfinite(out);
}

static void addCors() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  server.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
  server.sendHeader("Cache-Control", "no-store");
}

static void sendJson(int code, const String &body) {
  addCors();
  server.send(code, "application/json; charset=utf-8", body);
}

static void sendErr(int code, const char *msg) {
  sendJson(code, String("{\"ok\":false,\"err\":\"") + msg + "\"}");
}

static int axisIndexFromArg() {
  if (!server.hasArg("axis")) return -1;
  String a = server.arg("axis");
  a.toLowerCase();
  if (a == "0" || a == "pan") return 0;
  if (a == "1" || a == "pitch") return 1;
  return -1;
}

// ---------------------------------------------------------------- 标定持久化
static void loadCalibration() {
  prefs.begin("fd05", true);
  for (uint8_t i = 0; i < 2; i++) {
    char k[12];
    snprintf(k, sizeof(k), "pmin%u", (unsigned)i);
    uint16_t pmin = prefs.getUShort(k, 0);
    snprintf(k, sizeof(k), "pmax%u", (unsigned)i);
    uint16_t pmax = prefs.getUShort(k, 0);
    snprintf(k, sizeof(k), "smin%u", (unsigned)i);
    float smin = prefs.getFloat(k, NAN);
    snprintf(k, sizeof(k), "smax%u", (unsigned)i);
    float smax = prefs.getFloat(k, NAN);
    if (pmin && pmax && !isnan(smin) && !isnan(smax)) {
      // 存过但校验失败的旧值会自动回落到出厂值，保证"永远能开机"
      if (!axes[i].applyCal(pmin, pmax, smin, smax)) {
        Serial.printf("[cal] joint%d 存储值非法，使用出厂值\n", i);
      }
    }
  }
  seq.setBpm(prefs.getFloat("bpm", BPM_DEFAULT));
  prefs.end();
}

static void saveAxisCal(uint8_t i) {
  prefs.begin("fd05", false);
  char k[12];
  const AxisCal &c = axes[i].cal();
  snprintf(k, sizeof(k), "pmin%u", (unsigned)i);
  prefs.putUShort(k, c.pulseMinUs);
  snprintf(k, sizeof(k), "pmax%u", (unsigned)i);
  prefs.putUShort(k, c.pulseMaxUs);
  snprintf(k, sizeof(k), "smin%u", (unsigned)i);
  prefs.putFloat(k, c.softMin);
  snprintf(k, sizeof(k), "smax%u", (unsigned)i);
  prefs.putFloat(k, c.softMax);
  prefs.end();
}

// ---------------------------------------------------------------- 状态 JSON
static String stateJson() {
  char buf[900];
  const AxisCal &c0 = axes[0].cal();
  const AxisCal &c1 = axes[1].cal();
  IPAddress ip = g_netSta ? WiFi.localIP() : WiFi.softAPIP();
  int32_t rssi = g_netSta ? (int32_t)WiFi.RSSI() : 0;
  snprintf(buf, sizeof(buf),
           "{\"ok\":true,\"fw\":\"%s\",\"uptime\":%.1f,\"estop\":%s,\"homed\":%s,\"manual\":%s,"
           "\"preset\":\"%s\",\"bpm\":%.1f,\"beatPhase\":%.3f,"
           "\"net\":{\"mode\":\"%s\",\"ip\":\"%s\",\"rssi\":%d},"
           "\"joints\":["
           "{\"name\":\"%s\",\"pos\":%.2f,\"target\":%.2f,\"vel\":%.2f,"
           "\"softMin\":%.1f,\"softMax\":%.1f,\"hardMin\":%.1f,\"hardMax\":%.1f,"
           "\"pulseMinUs\":%u,\"pulseMaxUs\":%u,\"pulseUs\":%u,\"maxSpeed\":%.1f,\"heat\":%.3f},"
           "{\"name\":\"%s\",\"pos\":%.2f,\"target\":%.2f,\"vel\":%.2f,"
           "\"softMin\":%.1f,\"softMax\":%.1f,\"hardMin\":%.1f,\"hardMax\":%.1f,"
           "\"pulseMinUs\":%u,\"pulseMaxUs\":%u,\"pulseUs\":%u,\"maxSpeed\":%.1f,\"heat\":%.3f}]}",
           FD_FW_VERSION, millis() / 1000.0f, g_estop ? "true" : "false", g_homed ? "true" : "false",
           g_manual ? "true" : "false", seq.presetName(), seq.bpm(), seq.beatPhase(), g_netSta ? "sta" : "ap",
           ip.toString().c_str(), (int)rssi,
           axes[0].name(), axes[0].pos(), axes[0].target(), axes[0].vel(), c0.softMin, c0.softMax,
           axes[0].cfg().hardMin, axes[0].cfg().hardMax, c0.pulseMinUs, c0.pulseMaxUs, axes[0].pulseUs(),
           axes[0].cfg().maxSpeedDegS, axes[0].heat(),
           axes[1].name(), axes[1].pos(), axes[1].target(), axes[1].vel(), c1.softMin, c1.softMax,
           axes[1].cfg().hardMin, axes[1].cfg().hardMax, c1.pulseMinUs, c1.pulseMaxUs, axes[1].pulseUs(),
           axes[1].cfg().maxSpeedDegS, axes[1].heat());
  return String(buf);
}

// ---------------------------------------------------------------- 动作控制
static void setEstop(bool on) {
  g_estop = on;
  for (uint8_t i = 0; i < 2; i++) {
    if (on) axes[i].latchStop();
    else axes[i].clearLatch();
  }
  if (on) {
    seq.setPreset(Preset::Center);
  } else {
    g_manual = true; // 解除后停在原地，等人重新下指令，避免突然续跑
    for (uint8_t i = 0; i < 2; i++) axes[i].hold();
  }
  Serial.printf("[safety] estop=%d\n", on);
}

static void startHome() {
  g_manual = true;
  g_homed = false;
  g_homeReq = true;
  g_homeStartMs = millis();
  for (uint8_t i = 0; i < 2; i++) axes[i].setTarget(0.0f, HOME_SPEED_DEG_S);
  Serial.println("[home] start");
}

// ---------------------------------------------------------------- HTTP 处理
static void handleRoot() {
  addCors();
  server.sendHeader("Cache-Control", "max-age=60");
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

static void handleState() { sendJson(200, stateJson()); }

static void handlePose() {
  float pan, pitch, speed = 0.0f;
  if (!parseFloatArg("pan", pan) || !parseFloatArg("pitch", pitch)) return sendErr(400, "need pan,pitch");
  if (g_estop) return sendErr(423, "estop latched");
  const uint32_t now = millis();
  if (now - g_lastCmdMs < CMD_MIN_INTERVAL_MS) return sendErr(429, "too fast");
  g_lastCmdMs = now;

  parseFloatArg("speed", speed);
  if (speed <= 0.0f) speed = 40.0f;
  g_manual = true;
  seq.setPreset(Preset::Center);
  axes[0].setTarget(pan, speed);
  axes[1].setTarget(pitch, speed);
  g_follow = server.hasArg("stream");
  sendJson(200, stateJson());
}

static void handleJog() {
  int i = axisIndexFromArg();
  float delta;
  if (i < 0) return sendErr(400, "bad axis");
  if (!parseFloatArg("delta", delta)) return sendErr(400, "need delta");
  if (g_estop) return sendErr(423, "estop latched");
  g_manual = true;
  seq.setPreset(Preset::Center);
  axes[i].setTarget(axes[i].target() + delta, 30.0f);
  sendJson(200, stateJson());
}

static void handlePreset() {
  if (!server.hasArg("name")) return sendErr(400, "need name");
  if (g_estop) return sendErr(423, "estop latched");
  if (!seq.setByName(server.arg("name").c_str())) return sendErr(400, "unknown preset");
  g_manual = false;
  g_follow = false;
  sendJson(200, stateJson());
}

static void handleBpm() {
  float v;
  if (!parseFloatArg("v", v)) return sendErr(400, "need v");
  seq.setBpm(v); // 内部已夹到 40..160
  prefs.begin("fd05", false);
  prefs.putFloat("bpm", seq.bpm());
  prefs.end();
  sendJson(200, stateJson());
}

static void handleEstop() {
  setEstop(true);
  sendJson(200, stateJson());
}

static void handleEstopClear() {
  setEstop(false);
  sendJson(200, stateJson());
}

static void handleHome() {
  if (g_estop) return sendErr(423, "estop latched");
  startHome();
  sendJson(200, stateJson());
}

static void handleCalib() {
  int i = axisIndexFromArg();
  if (i < 0) return sendErr(400, "bad axis");
  float pmin, pmax, smin, smax;
  if (!parseFloatArg("pmin", pmin) || !parseFloatArg("pmax", pmax) || !parseFloatArg("smin", smin) ||
      !parseFloatArg("smax", smax))
    return sendErr(400, "need pmin,pmax,smin,smax");
  if (g_estop) return sendErr(423, "estop latched");

  const bool ok = axes[i].applyCal((uint16_t)(pmin + 0.5f), (uint16_t)(pmax + 0.5f), smin, smax);
  if (!ok) return sendErr(422, "cal rejected by limits");
  saveAxisCal(i);
  sendJson(200, stateJson());
}

static void handleCalibReset() {
  int i = axisIndexFromArg();
  if (i < 0) return sendErr(400, "bad axis");
  axes[i].restoreDefaultCal();
  saveAxisCal(i);
  sendJson(200, stateJson());
}

static void handleNotFound() {
  addCors();
  server.send(404, "text/plain; charset=utf-8", "not found");
}

// ---------------------------------------------------------------- 网络
static void startNetwork() {
  if (strlen(FD_STA_SSID) > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(FD_HOSTNAME);
    WiFi.begin(FD_STA_SSID, FD_STA_PASS);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < FD_STA_TIMEOUT_MS) delay(100);
    g_netSta = (WiFi.status() == WL_CONNECTED);
  }
  if (!g_netSta) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(FD_AP_SSID, FD_AP_PASS);
    delay(200);
  }
  MDNS.begin(FD_HOSTNAME);
  MDNS.addService("http", "tcp", 80);
  IPAddress ip = g_netSta ? WiFi.localIP() : WiFi.softAPIP();
  Serial.printf("[net] mode=%s ssid=%s ip=%s http://%s/  (mdns: http://%s.local/)\n", g_netSta ? "STA" : "AP",
                g_netSta ? FD_STA_SSID : FD_AP_SSID, ip.toString().c_str(), ip.toString().c_str(), FD_HOSTNAME);
}

// ---------------------------------------------------------------- 主体
void setup() {
  Serial.begin(115200);
  delay(150);
  Serial.printf("\n=== FigureDrive G1-05 fw %s ===\n", FD_FW_VERSION);

  for (uint8_t i = 0; i < 2; i++) axes[i].begin(JOINT_CFG[i]);
  seq.begin(BPM_DEFAULT);
  loadCalibration();
#if USE_ESTOP_BTN
  pinMode(PIN_ESTOP_BTN, INPUT_PULLUP);
#endif
#if PIN_STATUS_LED != 255
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, HIGH);
#endif

  startNetwork();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/state", HTTP_GET, handleState);
  server.on("/api/pose", HTTP_POST, handlePose);
  server.on("/api/jog", HTTP_POST, handleJog);
  server.on("/api/preset", HTTP_POST, handlePreset);
  server.on("/api/bpm", HTTP_POST, handleBpm);
  server.on("/api/estop", HTTP_POST, handleEstop);
  server.on("/api/estop/clear", HTTP_POST, handleEstopClear);
  server.on("/api/home", HTTP_POST, handleHome);
  server.on("/api/calib", HTTP_POST, handleCalib);
  server.on("/api/calib/reset", HTTP_POST, handleCalibReset);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("[http] server started on :80");

  g_bootMs = millis();
  g_lastLoopMs = g_bootMs;
}

void loop() {
  server.handleClient();

  const uint32_t now = millis();
  float dt = (now - g_lastLoopMs) / 1000.0f;
  g_lastLoopMs = now;

  // 物理急停按钮（低电平触发，去抖靠"已锁存"判断）
#if USE_ESTOP_BTN
  if (digitalRead(PIN_ESTOP_BTN) == LOW && !g_estop) setEstop(true);
#endif

  // 上电自动回零：等舵机上电稳定，再低速回 0°
  if (!g_homeReq && !g_homed && !g_estop && now - g_bootMs > HOME_DELAY_MS) startHome();

  // 跟随模式断流保护
  if (g_follow && now - g_lastCmdMs > FOLLOW_TIMEOUT_MS) {
    g_follow = false;
    for (uint8_t i = 0; i < 2; i++) axes[i].hold();
    Serial.println("[safety] follow timeout -> hold");
  }

  // 回零到位 / 超时
  if (g_homeReq) {
    if (!axes[0].moving() && !axes[1].moving()) {
      g_homeReq = false;
      g_homed = true;
      Serial.println("[home] done");
    } else if (now - g_homeStartMs > HOME_TIMEOUT_MS) {
      g_homeReq = false;
      g_homed = false;
      for (uint8_t i = 0; i < 2; i++) axes[i].hold();
      Serial.println("[home] TIMEOUT, 请检查供电/机械卡阻");
    }
  }

  // 序列器输出（手动模式与急停状态下不接管）
  if (!g_estop && !g_manual && !g_homeReq) {
    float panT = 0.0f, pitchT = 0.0f;
    seq.update(dt, panT, pitchT);
    axes[0].setTarget(panT);
    axes[1].setTarget(pitchT);
  }

  for (uint8_t i = 0; i < 2; i++) axes[i].update(dt);
}
