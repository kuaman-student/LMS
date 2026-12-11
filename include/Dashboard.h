// Dashboard.h
#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "Config.h"

// Queue & telemetry callbacks wired by main.cpp
using EnqueueCmdFn  = bool (*)(const BotCommand &cmd);
using CopyTelemFn   = void (*)(TelemetryData &out);
using CopyLogsFn    = void (*)(char *dst, size_t dstLen, uint16_t &outRev);
using ClearLogsFn   = void (*)();

class Dashboard {
public:
    void begin(EnqueueCmdFn enqFn, CopyTelemFn telemFn, CopyLogsFn logsFn, ClearLogsFn clearLogsFn) {
        _enqueueCmd = enqFn;
        _copyTelem  = telemFn;
        _copyLogs   = logsFn;
        _clearLogs  = clearLogsFn;

#if ENABLE_DASHBOARD
        WiFi.mode(WIFI_AP);
        WiFi.softAPConfig(
            IPAddress(192, 168, 4, 1),
            IPAddress(192, 168, 4, 1),
            IPAddress(255, 255, 255, 0)
        );
        WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);

        _server.on("/",           HTTP_GET,  [this]() { handleRoot(); });
        _server.on("/state",      HTTP_GET,  [this]() { handleState(); });
        _server.on("/cmd",        HTTP_POST, [this]() { handleCmd(); });
        _server.on("/logs/clear", HTTP_POST, [this]() { handleClearLogs(); });
        _server.onNotFound([this]() { handleRoot(); });
        _server.begin();

        xTaskCreatePinnedToCore(
            serverTaskTrampoline,
            "DashTask",
            6144,
            this,
            1,
            &_taskHandle,
            0
        );
#endif
    }

    String getApIpString() const {
#if ENABLE_DASHBOARD
        return WiFi.softAPIP().toString();
#else
        return "OFF";
#endif
    }

private:
    EnqueueCmdFn _enqueueCmd = nullptr;
    CopyTelemFn  _copyTelem  = nullptr;
    CopyLogsFn   _copyLogs   = nullptr;
    ClearLogsFn  _clearLogs  = nullptr;

#if ENABLE_DASHBOARD
    WebServer    _server{80};
    TaskHandle_t _taskHandle = nullptr;
    char         _jsonBuf[4200] = {0};
    char         _logBuf[1600]  = {0};

    static void serverTaskTrampoline(void *arg) {
        Dashboard *self = static_cast<Dashboard *>(arg);
        for (;;) {
            self->_server.handleClient();
            vTaskDelay(pdMS_TO_TICKS(8));
        }
    }

    static void jsonEscape(const char *src, char *dst, size_t dstLen) {
        if (!dst || dstLen == 0) return;
        size_t j = 0;
        if (!src) { dst[0] = '\0'; return; }
        for (size_t i = 0; src[i] != '\0' && j + 2 < dstLen; i++) {
            char c = src[i];
            if (c == '"' || c == '\\') {
                dst[j++] = '\\';
                dst[j++] = c;
            } else if (c == '\n') {
                dst[j++] = '\\';
                dst[j++] = 'n';
            } else if (c == '\r') {
                dst[j++] = '\\';
                dst[j++] = 'r';
            } else if ((uint8_t)c >= 0x20) {
                dst[j++] = c;
            }
        }
        dst[j] = '\0';
    }

    bool postCmd(const BotCommand &cmd) {
        if (!_enqueueCmd) return false;
        return _enqueueCmd(cmd);
    }

    void handleClearLogs() {
        if (_clearLogs) _clearLogs();
        _server.send(200, "application/json", "{\"ok\":true}");
    }

    void handleState() {
        TelemetryData t;
        memset(&t, 0, sizeof(t));
        if (_copyTelem) _copyTelem(t);

        uint16_t logRev = 0;
        if (_copyLogs) {
            _copyLogs(_logBuf, sizeof(_logBuf), logRev);
        } else {
            _logBuf[0] = '\0';
        }

        char statusEsc[120], testEsc[140], jTypeEsc[48], jMoveEsc[32], jPhaseEsc[64];
        char pRawEsc[104], pSolvedEsc[104], logsEsc[2000];

        jsonEscape(t.statusMsg,  statusEsc,  sizeof(statusEsc));
        jsonEscape(t.lastTestMsg,testEsc,    sizeof(testEsc));
        jsonEscape(t.juncType,   jTypeEsc,   sizeof(jTypeEsc));
        jsonEscape(t.juncMove,   jMoveEsc,   sizeof(jMoveEsc));
        jsonEscape(t.juncPhase,  jPhaseEsc,  sizeof(jPhaseEsc));
        jsonEscape(t.pathRaw,    pRawEsc,    sizeof(pRawEsc));
        jsonEscape(t.pathSolved, pSolvedEsc, sizeof(pSolvedEsc));
        jsonEscape(_logBuf,      logsEsc,    sizeof(logsEsc));

        int n = snprintf(
            _jsonBuf, sizeof(_jsonBuf),
            "{"
            "\"state\":%u,\"loopHz\":%u,"
            "\"irCal\":%s,\"imuCal\":%s,\"imuFound\":%s,\"nvsSaved\":%s,\"line\":%s,"
            "\"paramRev\":%u,\"logRev\":%u,"
            "\"ir\":[%u,%u,%u,%u,%u,%u,%u,%u],"
            "\"irMin\":[%u,%u,%u,%u,%u,%u,%u,%u],"
            "\"irMax\":[%u,%u,%u,%u,%u,%u,%u,%u],"
            "\"irPos\":%u,\"irErr\":%d,"
            "\"yaw\":%.2f,\"gyroZ\":%.2f,"
            "\"encL\":%ld,\"encR\":%ld,"
            "\"distL\":%.1f,\"distR\":%.1f,\"distAvg\":%.1f,"
            "\"velL\":%.1f,\"velR\":%.1f,\"velAvg\":%.1f,"
            "\"pwmL\":%d,\"pwmR\":%d,"
            "\"p\":%.4f,\"i\":%.4f,\"d\":%.4f,"
            "\"flags\":{\"ir\":%s,\"imu\":%s,\"enc\":%s,\"motor\":%s,\"led\":%s},"
            "\"params\":{\"kp\":%.5f,\"ki\":%.5f,\"kd\":%.5f,\"basePwm\":%d,\"maxPwm\":%d,\"lineMode\":%u},"
            "\"status\":\"%s\",\"lastTest\":\"%s\","
            "\"juncType\":\"%s\",\"juncMove\":\"%s\",\"juncPhase\":\"%s\","
            "\"juncRaw\":%u,\"juncConf\":%u,\"juncAdvMm\":%.1f,"
            "\"juncCount\":%u,\"juncFalse\":%u,"
            "\"mazeMode\":%u,\"pathLen\":%u,\"replayIdx\":%u,"
            "\"pathRaw\":\"%s\",\"pathSolved\":\"%s\","
            "\"logs\":\"%s\""
            "}",
            t.state, t.loopHz,
            t.irCalibrated ? "true" : "false",
            t.imuCalibrated ? "true" : "false",
            t.imuFound ? "true" : "false",
            t.nvsSaved ? "true" : "false",
            t.lineDetected ? "true" : "false",
            t.paramRev, logRev,
            t.irVal[0], t.irVal[1], t.irVal[2], t.irVal[3],
            t.irVal[4], t.irVal[5], t.irVal[6], t.irVal[7],
            t.irMin[0], t.irMin[1], t.irMin[2], t.irMin[3],
            t.irMin[4], t.irMin[5], t.irMin[6], t.irMin[7],
            t.irMax[0], t.irMax[1], t.irMax[2], t.irMax[3],
            t.irMax[4], t.irMax[5], t.irMax[6], t.irMax[7],
            t.irPos, (int)t.irErr,
            t.yawDeg, t.gyroZ,
            (long)t.encL, (long)t.encR,
            t.distL, t.distR, t.distAvg,
            t.velL, t.velR, t.velAvg,
            (int)t.pwmL, (int)t.pwmR,
            t.pTerm, t.iTerm, t.dTerm,
            t.flags.irOn ? "true" : "false",
            t.flags.imuOn ? "true" : "false",
            t.flags.encOn ? "true" : "false",
            t.flags.motorOn ? "true" : "false",
            t.flags.ledOn ? "true" : "false",
            t.params.kp, t.params.ki, t.params.kd,
            (int)t.params.basePwm, (int)t.params.maxPwm, (unsigned)t.params.lineMode,
            statusEsc, testEsc,
            jTypeEsc, jMoveEsc, jPhaseEsc,
            (unsigned)t.juncRaw, (unsigned)t.juncConf, t.juncAdvMm,
            (unsigned)t.juncCount, (unsigned)t.juncFalseCount,
            (unsigned)t.mazeMode, (unsigned)t.pathLen, (unsigned)t.replayIdx,
            pRawEsc, pSolvedEsc,
            logsEsc
        );

        if (n < 0 || n >= (int)sizeof(_jsonBuf)) {
            _server.send(500, "application/json", "{\"error\":\"json_overflow\"}");
            return;
        }
        _server.send(200, "application/json", _jsonBuf);
    }

    void handleCmd() {
        if (!_server.hasArg("plain")) {
            _server.send(400, "application/json", "{\"ok\":false,\"err\":\"no_body\"}");
            return;
        }
        String body = _server.arg("plain");
        String act  = extractJsonString(body, "action");

        TelemetryData cur;
        memset(&cur, 0, sizeof(cur));
        if (_copyTelem) _copyTelem(cur);

        BotCommand cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.params = cur.params;
        cmd.flags  = cur.flags;
        cmd.value  = extractJsonFloat(body, "value", 0.0f);

        if (act == "run_pid") {
            cmd.type = CMD_RUN_PID;
        } else if (act == "center_line") {
            cmd.type = CMD_CENTER_LINE;
        } else if (act == "estop") {
            cmd.type = CMD_ESTOP;
        } else if (act == "calib_imu") {
            cmd.type = CMD_CALIB_IMU;
        } else if (act == "calib_ir") {
            cmd.type = CMD_CALIB_IR;
        } else if (act == "calib_both") {
            cmd.type = CMD_CALIB_BOTH;
        } else if (act == "zero_yaw") {
            cmd.type = CMD_ZERO_YAW;
        } else if (act == "zero_enc") {
            cmd.type = CMD_ZERO_ENC;
        } else if (act == "turn") {
            cmd.type = CMD_TURN;
        } else if (act == "dist") {
            cmd.type = CMD_DIST;
        } else if (act == "set_params") {
            cmd.type          = CMD_SET_PARAMS;
            cmd.params.kp     = extractJsonFloat(body, "kp", cmd.params.kp);
            cmd.params.ki     = extractJsonFloat(body, "ki", cmd.params.ki);
            cmd.params.kd     = extractJsonFloat(body, "kd", cmd.params.kd);
            cmd.params.basePwm= (int16_t)extractJsonFloat(body, "basePwm", cmd.params.basePwm);
            cmd.params.maxPwm = (int16_t)extractJsonFloat(body, "maxPwm", cmd.params.maxPwm);
            cmd.params.lineMode = (uint8_t)extractJsonFloat(body, "lineMode", cmd.params.lineMode);
        } else if (act == "set_flags") {
            cmd.type        = CMD_SET_FLAGS;
            cmd.flags.irOn  = extractJsonBool(body, "ir",    cmd.flags.irOn);
            cmd.flags.imuOn = extractJsonBool(body, "imu",   cmd.flags.imuOn);
            cmd.flags.encOn = extractJsonBool(body, "enc",   cmd.flags.encOn);
            cmd.flags.motorOn = extractJsonBool(body, "motor", cmd.flags.motorOn);
            cmd.flags.ledOn = extractJsonBool(body, "led",   cmd.flags.ledOn);
        } else if (act == "save_nvs") {
            cmd.type = CMD_SAVE_NVS;
        } else if (act == "reset_nvs") {
            cmd.type = CMD_RESET_NVS;
        } else if (act == "clear_nvs") {
            cmd.type = CMD_CLEAR_NVS;
        } else if (act == "set_maze_mode") {
            cmd.type  = CMD_SET_MAZE_MODE;
            cmd.value = extractJsonFloat(body, "mode", 0.0f);
        } else if (act == "clear_path") {
            cmd.type  = CMD_CLEAR_PATH;
            cmd.value = extractJsonFloat(body, "clearFlash", 0.0f);
        } else {
            _server.send(400, "application/json", "{\"ok\":false,\"err\":\"unknown_action\"}");
            return;
        }

        bool ok = postCmd(cmd);
        _server.send(ok ? 200 : 503, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false,\"err\":\"queue_full\"}");
    }

    static String extractJsonString(const String &src, const char *key) {
        String pat = String("\"") + key + "\"";
        int idx = src.indexOf(pat);
        if (idx < 0) return "";
        int colon = src.indexOf(':', idx + pat.length());
        if (colon < 0) return "";
        int q1 = src.indexOf('"', colon + 1);
        if (q1 < 0) return "";
        int q2 = src.indexOf('"', q1 + 1);
        if (q2 < 0) return "";
        return src.substring(q1 + 1, q2);
    }

    static float extractJsonFloat(const String &src, const char *key, float defVal) {
        String pat = String("\"") + key + "\"";
        int idx = src.indexOf(pat);
        if (idx < 0) return defVal;
        int colon = src.indexOf(':', idx + pat.length());
        if (colon < 0) return defVal;
        int start = colon + 1;
        while (start < (int)src.length() && (src[start] == ' ' || src[start] == '\t')) start++;
        int end = start;
        while (end < (int)src.length() &&
               (isDigit(src[end]) || src[end] == '-' || src[end] == '+' || src[end] == '.')) {
            end++;
        }
        if (end <= start) return defVal;
        return src.substring(start, end).toFloat();
    }

    static bool extractJsonBool(const String &src, const char *key, bool defVal) {
        String pat = String("\"") + key + "\"";
        int idx = src.indexOf(pat);
        if (idx < 0) return defVal;
        int colon = src.indexOf(':', idx + pat.length());
        if (colon < 0) return defVal;
        String tail = src.substring(colon + 1);
        tail.trim();
        if (tail.startsWith("true"))  return true;
        if (tail.startsWith("false")) return false;
        return defVal;
    }

    void handleRoot() {
        static const char HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>LMS ProjectX Control</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0;font-family:system-ui,-apple-system,sans-serif}
  body{background:#0b1020;color:#e6edf7;padding:12px}
  .top{display:flex;flex-wrap:wrap;gap:8px;align-items:center;justify-content:space-between;background:#131b31;padding:10px 14px;border-radius:10px;border:1px solid #233054;margin-bottom:12px}
  .badge{padding:4px 10px;border-radius:999px;font-size:12px;font-weight:700;background:#1e2c52;color:#7dd3fc}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(310px,1fr));gap:12px}
  .card{background:#131b31;border:1px solid #233054;border-radius:10px;padding:12px}
  .card h3{font-size:14px;color:#93c5fd;margin-bottom:10px;border-bottom:1px solid #233054;padding-bottom:6px}
  .row{display:flex;flex-wrap:wrap;gap:6px;margin-bottom:8px;align-items:center}
  button{background:#2563eb;color:#fff;border:none;padding:7px 11px;border-radius:7px;font-size:12px;font-weight:600;cursor:pointer}
  button:hover{background:#1d4ed8}
  button.red{background:#dc2626} button.red:hover{background:#b91c1c}
  button.green{background:#059669} button.green:hover{background:#047857}
  button.sec{background:#28365c} button.sec:hover{background:#354778}
  input,select{background:#0b1020;color:#e6edf7;border:1px solid #2c3d6b;border-radius:6px;padding:5px 8px;font-size:12px;width:82px}
  label{font-size:12px;color:#cbd5e1;display:inline-flex;align-items:center;gap:4px}
  .bars{display:grid;grid-template-columns:repeat(8,1fr);gap:6px;height:86px;align-items:end;margin-top:6px}
  .bar-wrap{display:flex;flex-direction:column;align-items:center;height:100%;justify-content:flex-end}
  .bar{width:100%;background:#38bdf8;border-radius:4px 4px 0 0;min-height:2px}
  .kv{display:grid;grid-template-columns:1fr 1fr;gap:4px 10px;font-size:12px}
  .kv div{display:flex;justify-content:space-between;padding:2px 0;border-bottom:1px dashed #1e2a4a}
  .mono{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:11px;white-space:pre-wrap;background:#090d1a;padding:8px;border-radius:8px;border:1px solid #1e2a4a;max-height:170px;overflow:auto}
</style>
</head>
<body>
<div class="top">
  <div><strong>LMS ProjectX</strong> — <span id="stText">IDLE</span> | <span id="statusMsg">Ready</span></div>
  <div style="display:flex;gap:6px;align-items:center">
    <span class="badge" id="hzBadge">0 Hz</span>
    <span class="badge" id="calBadge">IR:-- IMU:--</span>
  </div>
</div>

<div class="grid">
  <div class="card">
    <h3>Drive &amp; Calibration</h3>
    <div class="row">
      <button class="green" onclick="sendCmd({action:'run_pid'})">Run PID</button>
      <button class="red" onclick="sendCmd({action:'estop'})">ESTOP</button>
      <button class="sec" onclick="sendCmd({action:'center_line'})">Center Line</button>
    </div>
    <div class="row">
      <button onclick="sendCmd({action:'calib_both'})">Calib Both</button>
      <button class="sec" onclick="sendCmd({action:'calib_ir'})">Calib IR</button>
      <button class="sec" onclick="sendCmd({action:'calib_imu'})">Calib IMU</button>
    </div>
    <div class="row">
      <button class="sec" onclick="sendCmd({action:'zero_yaw'})">Zero Yaw</button>
      <button class="sec" onclick="sendCmd({action:'zero_enc'})">Zero Enc</button>
    </div>
    <div class="row">
      <label>Turn° <input id="turnDeg" type="number" value="90" step="5"></label>
      <button class="sec" onclick="sendCmd({action:'turn',value:num('turnDeg')})">Turn</button>
      <label>Dist mm <input id="distMm" type="number" value="156" step="5"></label>
      <button class="sec" onclick="sendCmd({action:'dist',value:num('distMm')})">Move</button>
    </div>
  </div>

  <div class="card">
    <h3>PID &amp; Track Mode</h3>
    <div class="row">
      <label>Kp <input id="kp" type="number" step="0.001" value="0.025"></label>
      <label>Ki <input id="ki" type="number" step="0.001" value="0.000"></label>
      <label>Kd <input id="kd" type="number" step="0.005" value="0.180"></label>
    </div>
    <div class="row">
      <label>Base <input id="basePwm" type="number" step="5" value="110"></label>
      <label>Max <input id="maxPwm" type="number" step="5" value="185"></label>
      <label>Line <select id="lineMode" style="width:92px"><option value="0">WHITE</option><option value="1">BLACK</option></select></label>
    </div>
    <div class="row">
      <button class="green" onclick="applyParams()">Apply PID</button>
      <button class="sec" onclick="sendCmd({action:'save_nvs'})">Save NVS</button>
      <button class="sec" onclick="sendCmd({action:'reset_nvs'})">Reset Def</button>
      <button class="red" onclick="sendCmd({action:'clear_nvs'})">Clear NVS</button>
    </div>
  </div>

  <div class="card">
    <h3>LSRB Maze Solver</h3>
    <div class="row">
      <button class="sec" onclick="sendCmd({action:'set_maze_mode',mode:0})">Explore</button>
      <button class="green" onclick="sendCmd({action:'set_maze_mode',mode:1})">Replay</button>
      <button class="red" onclick="sendCmd({action:'clear_path',clearFlash:0})">Clear Path</button>
      <button class="red" onclick="sendCmd({action:'clear_path',clearFlash:1})">Wipe Flash</button>
    </div>
    <div class="kv">
      <div><span>Mode</span><strong id="mMode">EXPLORE</strong></div>
      <div><span>Step / Len</span><strong id="mIdx">0 / 0</strong></div>
      <div><span>Junction</span><strong id="mJunc">-</strong></div>
      <div><span>Move</span><strong id="mMove">-</strong></div>
    </div>
    <div style="margin-top:8px;font-size:12px">Raw: <span id="pRaw" class="mono" style="padding:2px 6px">-</span></div>
    <div style="margin-top:4px;font-size:12px">Solved: <span id="pSolved" class="mono" style="padding:2px 6px">-</span></div>
  </div>

  <div class="card">
    <h3>Telemetry &amp; Subsystems</h3>
    <div class="row">
      <label><input type="checkbox" id="fIr" onchange="applyFlags()"> IR</label>
      <label><input type="checkbox" id="fImu" onchange="applyFlags()"> IMU</label>
      <label><input type="checkbox" id="fEnc" onchange="applyFlags()"> Enc</label>
      <label><input type="checkbox" id="fMotor" onchange="applyFlags()"> Motor</label>
      <label><input type="checkbox" id="fLed" onchange="applyFlags()"> LED</label>
    </div>
    <div class="kv">
      <div><span>Pos / Err</span><strong id="tPos">3500 / 0</strong></div>
      <div><span>Yaw / GyroZ</span><strong id="tYaw">0.0° / 0.0</strong></div>
      <div><span>DistAvg</span><strong id="tDist">0.0 mm</strong></div>
      <div><span>VelAvg</span><strong id="tVel">0.0 mm/s</strong></div>
      <div><span>PWM L/R</span><strong id="tPwm">0 / 0</strong></div>
      <div><span>P / I / D</span><strong id="tPid">0 / 0 / 0</strong></div>
    </div>
    <div class="bars" id="irBars"></div>
  </div>
</div>

<div class="card" style="margin-top:12px">
  <h3>Event Log <button class="sec" style="float:right;padding:3px 8px" onclick="clearLogs()">Clear</button></h3>
  <div class="mono" id="logBox"></div>
</div>

<script>
const STATES = [
  "IDLE","CALIB_IMU","CALIB_IR","PID_RUN","CENTER_LINE",
  "PID_RECOVER_TURN","PID_RECOVER_MOVE","JUNC_ADVANCE","JUNC_WAIT",
  "JUNC_TURN","TURN_TEST","DIST_TEST","ESTOP"
];
let dirtyParams = false;
let lastParamRev = -1;

const barsEl = document.getElementById("irBars");
for (let i=0;i<8;i++){
  barsEl.innerHTML += `<div class="bar-wrap"><div class="bar" id="b${i}"></div><span style="font-size:10px">${i}</span></div>`;
}
["kp","ki","kd","basePwm","maxPwm","lineMode"].forEach(id=>{
  document.getElementById(id).addEventListener("input", ()=>dirtyParams=true);
  document.getElementById(id).addEventListener("change", ()=>dirtyParams=true);
});

function num(id){ return parseFloat(document.getElementById(id).value) || 0; }
async function sendCmd(obj){
  await fetch("/cmd",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(obj)});
}
async function clearLogs(){
  await fetch("/logs/clear",{method:"POST"});
}
function applyParams(){
  dirtyParams = false;
  sendCmd({
    action:"set_params",
    kp:num("kp"), ki:num("ki"), kd:num("kd"),
    basePwm:num("basePwm"), maxPwm:num("maxPwm"), lineMode:num("lineMode")
  });
}
function applyFlags(){
  sendCmd({
    action:"set_flags",
    ir:document.getElementById("fIr").checked,
    imu:document.getElementById("fImu").checked,
    enc:document.getElementById("fEnc").checked,
    motor:document.getElementById("fMotor").checked,
    led:document.getElementById("fLed").checked
  });
}

async function poll(){
  try{
    const r = await fetch("/state",{cache:"no-store"});
    if(!r.ok) return;
    const d = await r.json();
    document.getElementById("stText").textContent = STATES[d.state] || d.state;
    document.getElementById("statusMsg").textContent = d.status || "";
    document.getElementById("hzBadge").textContent = (d.loopHz||0) + " Hz";
    document.getElementById("calBadge").textContent = `IR:${d.irCal?"OK":"NO"} IMU:${d.imuCal?"OK":"NO"}`;

    if(!dirtyParams && d.paramRev !== lastParamRev && d.params){
      lastParamRev = d.paramRev;
      document.getElementById("kp").value = d.params.kp;
      document.getElementById("ki").value = d.params.ki;
      document.getElementById("kd").value = d.params.kd;
      document.getElementById("basePwm").value = d.params.basePwm;
      document.getElementById("maxPwm").value = d.params.maxPwm;
      document.getElementById("lineMode").value = d.params.lineMode;
    }

    if(d.flags){
      document.getElementById("fIr").checked = d.flags.ir;
      document.getElementById("fImu").checked = d.flags.imu;
      document.getElementById("fEnc").checked = d.flags.enc;
      document.getElementById("fMotor").checked = d.flags.motor;
      document.getElementById("fLed").checked = d.flags.led;
    }

    document.getElementById("mMode").textContent = d.mazeMode===1 ? "REPLAY" : "EXPLORE";
    document.getElementById("mIdx").textContent = `${d.replayIdx||0} / ${d.pathLen||0}`;
    document.getElementById("mJunc").textContent = `${d.juncType||"-"} (${d.juncPhase||"-"})`;
    document.getElementById("mMove").textContent = d.juncMove || "-";
    document.getElementById("pRaw").textContent = d.pathRaw || "-";
    document.getElementById("pSolved").textContent = d.pathSolved || "-";

    document.getElementById("tPos").textContent = `${d.irPos} / ${d.irErr}`;
    document.getElementById("tYaw").textContent = `${Number(d.yaw).toFixed(1)}° / ${Number(d.gyroZ).toFixed(1)}`;
    document.getElementById("tDist").textContent = `${Number(d.distAvg).toFixed(1)} mm`;
    document.getElementById("tVel").textContent = `${Number(d.velAvg).toFixed(1)} mm/s`;
    document.getElementById("tPwm").textContent = `${d.pwmL} / ${d.pwmR}`;
    document.getElementById("tPid").textContent = `${Number(d.p).toFixed(1)} / ${Number(d.i).toFixed(1)} / ${Number(d.d).toFixed(1)}`;

    if(Array.isArray(d.ir)){
      for(let i=0;i<8;i++){
        let pct = d.irCal ? Math.min(100, Math.max(2, d.ir[i]/10)) : Math.min(100, Math.max(2, d.ir[i]/25));
        document.getElementById("b"+i).style.height = pct + "%";
      }
    }
    const logBox = document.getElementById("logBox");
    if(logBox.textContent !== (d.logs||"")) logBox.textContent = d.logs || "";
  }catch(e){}
}
setInterval(poll, 160);
poll();
</script>
</body>
</html>
)rawliteral";
        _server.send(200, "text/html", HTML);
    }
#endif
};