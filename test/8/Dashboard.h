#pragma once
#include "Config.h"

#if ENABLE_DASHBOARD
#include <WiFi.h>
#include <WebServer.h>

void dashboardPushCommand(const BotCommand &cmd);
void dashboardGetTelemetry(TelemetryData &out);
void dashboardBuildLogsJson(String &outJson);

static WebServer _dashServer(80);
static char _jsonBuf[3200];

static const char DASH_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>ProjectX PID Console</title>
<style>
:root{--bg:#07090f;--card:#101422;--bdr:#1f2740;--txt:#e6edf7;--muted:#8896b3;--cyan:#00e5ff;--purp:#9b7bff;--amber:#ffb300;--red:#ff3b5c;--green:#00e676}
*{box-sizing:border-box;font-family:system-ui,-apple-system,monospace}
body{margin:0;background:var(--bg);color:var(--txt);padding:0 8px 16px}
.topbar{position:sticky;top:0;z-index:50;background:rgba(7,9,15,.96);backdrop-filter:blur(6px);border-bottom:1px solid var(--bdr);padding:6px 8px;display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:6px;margin:0 -8px 7px}
.brand{font-weight:800;color:var(--cyan);font-size:14px;letter-spacing:.4px}
.pill{padding:2px 8px;border-radius:99px;font-size:10px;font-weight:700;background:#1a2238;color:var(--cyan);display:inline-block}
.pill.raw{background:#3a2b08;color:var(--amber)}
.pill.cal{background:#093326;color:var(--green)}
.pill.err{background:#3d0d18;color:var(--red)}
.top-btns{display:flex;gap:5px;flex-wrap:wrap}
.grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:7px;max-width:1520px;margin:0 auto}
.full{grid-column:1/-1}
.card{background:var(--card);border:1px solid var(--bdr);border-radius:10px;padding:8px 9px;display:flex;flex-direction:column;justify-content:space-between}
.chdr{display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;font-size:11.5px;font-weight:700;color:#c9d6f0;gap:6px}
button{border:none;border-radius:6px;padding:6px 8px;font-weight:700;font-size:11px;cursor:pointer;color:#07090f;background:var(--cyan);white-space:nowrap}
button:active{opacity:.75}
.btn-stop{background:var(--red);color:#fff;font-size:12px}
.btn-stop.flash{box-shadow:0 0 0 3px #fff}
.btn-start{background:var(--green);color:#07090f;font-size:12px}
.btn-sec{background:#1f2842;color:var(--txt)}
.btn-purp{background:var(--purp);color:#07090f}
.btn-amb{background:var(--amber);color:#07090f}
.btn-danger{background:#3b1220;color:#ff6b84;border:1px solid #6b1d33}
.row{display:flex;flex-wrap:wrap;gap:5px;margin-top:5px}
.row button{flex:1;min-width:52px}
.tgrid{display:grid;grid-template-columns:repeat(3,1fr);gap:5px}
.tbox{background:#0b0f1b;border:1px solid var(--bdr);border-radius:6px;padding:4px 6px;display:flex;justify-content:space-between;align-items:center;font-size:11px;font-weight:700}
.sw{position:relative;width:34px;height:18px;flex-shrink:0}
.sw input{opacity:0;width:0;height:0}
.sl{position:absolute;inset:0;background:#26304d;border-radius:18px;transition:.18s;cursor:pointer}
.sl:before{content:"";position:absolute;height:12px;width:12px;left:3px;bottom:3px;background:#fff;border-radius:50%;transition:.18s}
.sw input:checked+.sl{background:var(--cyan)}
.sw input:checked+.sl:before{transform:translateX(16px)}
.compwrap{display:flex;align-items:center;justify-content:space-evenly;gap:8px}
#compass{width:114px;height:114px;flex-shrink:0}
.bignum{font-size:20px;font-weight:800;color:var(--cyan);line-height:1.1}
.sub{font-size:10px;color:var(--muted)}
.irgrid{display:grid;grid-template-columns:repeat(8,minmax(0,1fr));gap:5px;margin-top:5px}
.irtile{background:#090c16;border:1px solid #1b2238;border-radius:7px;padding:4px 5px}
.irtop{display:flex;justify-content:space-between;font-size:10px;margin-bottom:2px}
.irsub{font-size:9px;color:var(--muted);text-align:right;margin-top:1px}
canvas.irc{width:100%;height:34px;display:block}
.posbar{position:relative;height:7px;background:#182036;border-radius:99px;margin:3px 0 4px}
.posdot{position:absolute;top:-2.5px;width:12px;height:12px;border-radius:50%;background:var(--cyan);transform:translateX(-50%);left:50%}
.pid-split{display:grid;grid-template-columns:1fr 1.35fr;gap:10px;align-items:start}
.mbar-wrap{margin:4px 0}
.mbar-bg{position:relative;height:10px;background:#161d30;border-radius:5px;overflow:hidden}
.mbar-mid{position:absolute;left:50%;top:0;bottom:0;width:2px;background:#445275}
.mbar-fill{position:absolute;top:0;bottom:0;background:var(--cyan)}
.wavebox{background:#090c16;border:1px solid var(--bdr);border-radius:7px;padding:4px 7px;margin-top:6px}
.wavehdr{display:flex;justify-content:space-between;align-items:center;font-size:10px;color:var(--muted);margin-bottom:2px}
#errChart{width:100%;height:50px;display:block}
.pidlist{display:flex;flex-direction:column;gap:5px}
.prow{background:#0b0f1b;border:1px solid #1a2238;border-radius:7px;padding:4px 7px;display:grid;grid-template-columns:74px 24px 1fr 24px 64px;align-items:center;gap:5px}
.plbl{line-height:1.1}
.plbl b{display:block;font-size:11px;color:#d6e2f8}
.plbl small{display:block;font-size:9px;color:var(--muted)}
.stepbtn{padding:3px 0;font-size:13px;line-height:1;background:#1b243d;color:var(--cyan);border-radius:5px}
input[type=range]{width:100%;accent-color:var(--cyan);margin:0;height:16px}
input[type=number]{width:100%;background:#070a13;border:1px solid #2b3657;color:var(--cyan);border-radius:5px;padding:3px 2px;font-size:11px;font-weight:700;text-align:center}
.statbox{background:#0a0e1a;border:1px solid var(--bdr);border-radius:6px;padding:5px 7px;font-size:10.5px;color:#b8c7e6;margin-top:6px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.kv{display:grid;grid-template-columns:repeat(3,1fr);gap:5px;text-align:center}
.kv div{background:#0a0e1a;border:1px solid var(--bdr);border-radius:7px;padding:4px 3px}
.kv b{display:block;font-size:13px;color:var(--cyan);line-height:1.2}
.term{background:#05070c;border:1px solid #1c2640;border-radius:7px;padding:7px;height:125px;overflow-y:auto;font-family:monospace;font-size:11px;line-height:1.45;color:#9ef5c3}
button:disabled{opacity:.35;cursor:not-allowed}
button.on{background:var(--green);color:#07090f}
.path{background:#0a0e1a;border:1px solid var(--bdr);border-radius:7px;padding:6px 8px;margin-top:5px;font:700 15px monospace;letter-spacing:3px;word-break:break-all;min-height:32px}
.path .done{color:var(--muted)}
.path .next{background:var(--amber);color:#07090f;border-radius:3px}
@media(max-width:1060px){
  .grid{grid-template-columns:repeat(2,minmax(0,1fr))}
  .irgrid{grid-template-columns:repeat(4,minmax(0,1fr))}
  .pid-split{grid-template-columns:1fr}
}
@media(max-width:640px){
  .grid{grid-template-columns:1fr}
  .irgrid{grid-template-columns:repeat(2,minmax(0,1fr))}
  .prow{grid-template-columns:60px 24px 1fr 24px 58px;gap:4px}
}
</style>
</head>
<body>

<div class="topbar">
  <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap">
    <span class="brand">PROJECTX PID CONSOLE</span>
    <span id="stPill" class="pill">IDLE</span>
    <span id="hzPill" class="pill" style="color:var(--muted)">0 Hz</span>
  </div>
  <div class="top-btns">
    <button class="btn-start" onclick="cmd('run_pid')">START PID</button>
    <button class="btn-amb"   onclick="cmd('center')">CENTER ON LINE</button>
    <button id="estopBtn" class="btn-stop" onclick="cmd('estop')">STOP [E]</button>
  </div>
</div>

<div class="grid">

  <!-- 1. CONTROLS & CALIBRATION -->
  <div class="card">
    <div>
      <div class="chdr">
        <span>CONTROLS &amp; CALIBRATION</span>
        <button id="lineBtn" class="btn-sec" style="padding:3px 8px;font-size:10px" onclick="toggleLineMode()">WHITE LINE</button>
      </div>
      <div class="tgrid">
        <div class="tbox"><span>IR</span><label class="sw"><input id="t_ir" type="checkbox" checked onchange="sendFlags()"><span class="sl"></span></label></div>
        <div class="tbox"><span>IMU</span><label class="sw"><input id="t_imu" type="checkbox" checked onchange="sendFlags()"><span class="sl"></span></label></div>
        <div class="tbox"><span>ENC</span><label class="sw"><input id="t_enc" type="checkbox" checked onchange="sendFlags()"><span class="sl"></span></label></div>
        <div class="tbox"><span>MTR</span><label class="sw"><input id="t_mtr" type="checkbox" checked onchange="sendFlags()"><span class="sl"></span></label></div>
        <div class="tbox"><span>LED</span><label class="sw"><input id="t_led" type="checkbox" onchange="sendFlags()"><span class="sl"></span></label></div>
        <div class="tbox" style="justify-content:center;color:var(--muted);font-size:9.5px" title="Short press = E-Stop | Long press (&gt;1s) = clear Flash + IMU/IR calibration">P5: SHORT=STOP/LONG=CAL</div>
      </div>
      <div class="row" style="margin-top:6px">
        <button class="btn-purp" onclick="cmd('cal_imu')">IMU Calib</button>
        <button class="btn-purp" onclick="cmd('cal_ir')">IR 360&deg;</button>
        <button class="btn-amb"  onclick="cmd('cal_both')">Calib Both</button>
      </div>
      <div class="row">
        <button class="btn-start" onclick="cmd('run_pid')">FOLLOW LINE (PID)</button>
        <button class="btn-amb"   onclick="cmd('center')">CENTER LINE</button>
      </div>
    </div>
    <div id="statusMsg" class="statbox">Ready. Calibrate or press START PID.</div>
  </div>

  <!-- 2. LSM6DSO IMU COMPASS & TURN TESTS -->
  <div class="card">
    <div>
      <div class="chdr">
        <span>LSM6DSO IMU &amp; TURN TEST</span>
        <span id="imuBadge" class="pill raw">RAW</span>
      </div>
      <div class="compwrap">
        <canvas id="compass" width="180" height="180"></canvas>
        <div style="text-align:center;min-width:105px">
          <div class="sub">YAW (-180..+180)</div>
          <div id="yawVal" class="bignum">0.0&deg;</div>
          <div class="sub" style="margin-top:3px">GYRO Z RATE</div>
          <div id="gzVal" style="font-size:13px;font-weight:700;color:var(--purp)">0.0 dps</div>
          <button class="btn-sec" style="margin-top:5px;width:100%;padding:4px 6px" onclick="cmd('zero_yaw')">Zero Yaw</button>
        </div>
      </div>
      <div class="row" style="margin-top:6px">
        <button onclick="cmd('turn',-90)">-90&deg; Left</button>
        <button onclick="cmd('turn',90)">+90&deg; Right</button>
        <button class="btn-amb" onclick="cmd('turn',180)">180&deg; Turn</button>
      </div>
    </div>
    <div id="lastTestMsg" class="statbox">Last Test: --</div>
  </div>

  <!-- 3. ENCODERS & DISTANCE TESTS -->
  <div class="card">
    <div>
      <div class="chdr">
        <span>ENCODERS &amp; DISTANCE TEST</span>
        <button class="btn-sec" style="padding:3px 8px;font-size:10px" onclick="cmd('zero_enc')">Zero Both</button>
      </div>
      <div class="kv">
        <div><span class="sub">LEFT (mm)</span><b id="distL">0.0</b><span id="tkL" class="sub">0 tk</span></div>
        <div><span class="sub">RIGHT (mm)</span><b id="distR">0.0</b><span id="tkR" class="sub">0 tk</span></div>
        <div><span class="sub">AVG / DIFF</span><b id="distAvg">0.0</b><span id="distDiff" class="sub">Diff: 0.0</span></div>
      </div>
      <div class="row" style="margin-top:6px">
        <button onclick="cmd('dist',50)">50mm</button>
        <button onclick="cmd('dist',100)">100mm</button>
        <button onclick="cmd('dist',200)">200mm</button>
        <button class="btn-amb" onclick="cmd('dist',300)">300mm</button>
      </div>
      <div class="row">
        <button class="btn-sec" onclick="cmd('dist',-100)">-100mm Rev</button>
        <button class="btn-purp" onclick="cmd('dist',500)">500mm</button>
      </div>
    </div>
    <div class="row" style="align-items:center;margin-top:6px">
      <input id="customDist" type="number" value="150" style="flex:1;padding:5px" placeholder="mm">
      <button class="btn-sec" style="flex:1.2" onclick="cmd('dist', parseFloat(document.getElementById('customDist').value)||0)">Go Custom mm</button>
    </div>
  </div>

  <!-- 4. 8-CH IR ARRAY LIVE GRAPHS -->
  <div class="card full">
    <div class="chdr" style="margin-bottom:2px">
      <span>POLOLU QTRX-8RC (LIVE WAVEFORMS)</span>
      <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap">
        <span style="font-size:11px">Pos: <b id="irPos" style="color:var(--cyan)">3500</b> | Err: <b id="irErr" style="color:var(--purp)">0</b></span>
        <span id="lineDetBadge" class="pill err">NO LINE</span>
        <span id="irBadge" class="pill raw">RAW</span>
      </div>
    </div>
    <div class="posbar"><div id="posDot" class="posdot"></div></div>
    <div id="irGrid" class="irgrid"></div>
  </div>

  <!-- 4B. JUNCTION DETECTOR -->
  <div class="card full">
    <div class="chdr">
      <span>JUNCTION DETECTOR</span>
      <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap">
        <span id="jHits" class="sub">Sweep Hits L: 0 | R: 0</span>
        <span id="jVerdict" class="pill">--</span>
        <span id="jSweepUsed" class="pill">NO SWEEP</span>
        <span id="jPhase" class="pill">--</span>
      </div>
    </div>
    <div class="kv">
      <div><span class="sub">JUNCTION TYPE</span><b id="jType" class="bignum">--</b></div>
      <div><span class="sub">CHOSEN MOVE</span><b id="jMove" style="font-size:16px">--</b></div>
      <div><span class="sub">JUNCTIONS / FALSE</span><b id="jCnt">0 / 0</b><span id="jConfCnts" class="sub">C:0 U:0 R:0</span></div>
    </div>
    <div class="row" style="align-items:center;justify-content:space-between;margin-top:6px">
      <div style="display:flex;align-items:center;gap:5px;flex-wrap:wrap">
        <span class="sub">RAW:</span>
        <span id="jRawL" class="pill" style="opacity:.3">L</span>
        <span id="jRawR" class="pill" style="opacity:.3">R</span>
      </div>
      <span id="jCandInfo" class="sub">L:0% R:0% | W:0.0mm | Inv:0</span>
      <div style="display:flex;align-items:center;gap:5px;flex-wrap:wrap">
        <span class="sub">CONFIRMED:</span>
        <span id="jConfL" class="pill" style="opacity:.3">L</span>
        <span id="jConfS" class="pill" style="opacity:.3">S</span>
        <span id="jConfR" class="pill" style="opacity:.3">R</span>
        <span id="jConfF" class="pill" style="opacity:.3">FINISH</span>
      </div>
    </div>
    <div class="mbar-wrap" style="margin-top:6px">
      <div class="sub" style="display:flex;justify-content:space-between"><span>Advance Progress</span><span id="jAdvTxt">0.0 / 156 mm</span></div>
      <div class="mbar-bg"><div id="jAdvBar" class="mbar-fill" style="left:0;width:0%"></div></div>
    </div>
  </div>

  <!-- 4C. LSRB MAZE PATH -->
  <div class="card full">
    <div class="chdr">
      <span>LSRB MAZE PATH</span>
      <span id="mInfo" class="pill">--</span>
    </div>
    <div class="row" style="margin-top:0">
      <button id="mExp" class="btn-sec" onclick="cmd('set_mode',0)">Explore (Run 1)</button>
      <button id="mRep" class="btn-sec" onclick="cmd('set_mode',1)">Replay (Run 2)</button>
      <button id="mClr" class="btn-danger" onclick="clearPath()">Clear Path</button>
    </div>
    <div class="sub" style="margin-top:6px">Raw moves (jaise record hue)</div>
    <div id="pRaw" class="path">--</div>
    <div class="sub" style="margin-top:6px">Solved path (dead ends hata ke)</div>
    <div id="pSol" class="path">--</div>
  </div>

  <!-- 5. PID TUNING & LIVE MOTOR OUTPUT -->
  <div class="card full">
    <div class="chdr">
      <span>BASIC PID TUNING &amp; MOTOR OUTPUT</span>
      <span id="nvsBadge" class="pill">CODE DEFAULTS</span>
    </div>

    <div class="pid-split">
      <div>
        <div class="kv">
          <div><span class="sub">SPEED (mm/s)</span><b id="velMM">0.0</b></div>
          <div><span class="sub">SPEED (cm/s)</span><b id="velCM">0.0</b></div>
          <div><span class="sub">L / R PWM</span><b id="pwmTxt">0 / 0</b></div>
        </div>
        <div class="mbar-wrap">
          <div class="sub" style="display:flex;justify-content:space-between"><span>Left Motor</span><span id="pwmL">0</span></div>
          <div class="mbar-bg"><div class="mbar-mid"></div><div id="barL" class="mbar-fill"></div></div>
        </div>
        <div class="mbar-wrap">
          <div class="sub" style="display:flex;justify-content:space-between"><span>Right Motor</span><span id="pwmR">0</span></div>
          <div class="mbar-bg"><div class="mbar-mid"></div><div id="barR" class="mbar-fill"></div></div>
        </div>
        <div class="wavebox">
          <div class="wavehdr">
            <span>LINE ERROR (&plusmn;3500)</span>
            <span id="pidTerms" style="color:var(--cyan)">P:0.0 I:0.0 D:0.0</span>
          </div>
          <canvas id="errChart" width="360" height="50"></canvas>
        </div>
        <div class="row" style="margin-top:6px">
          <button class="btn-start"  onclick="cmd('save_nvs')">Save Flash</button>
          <button class="btn-sec"    onclick="cmd('reset_nvs')">Reset Defaults</button>
          <button class="btn-danger" onclick="clearFlash()">Clear Flash</button>
        </div>
      </div>

      <div class="pidlist">
        <div class="prow">
          <div class="plbl"><b>Base PWM</b><small>def: 110</small></div>
          <button class="stepbtn" onclick="nudge('base',-5,0)">&minus;</button>
          <input id="s_base" type="range" min="30" max="240" step="1" value="110" oninput="syncP('base',this.value)">
          <button class="stepbtn" onclick="nudge('base',5,0)">+</button>
          <input id="n_base" type="number" min="30" max="240" step="1" value="110" onchange="syncP('base',this.value)">
        </div>
        <div class="prow">
          <div class="plbl"><b>Max PWM</b><small>def: 185</small></div>
          <button class="stepbtn" onclick="nudge('max',-5,0)">&minus;</button>
          <input id="s_max" type="range" min="60" max="255" step="1" value="185" oninput="syncP('max',this.value)">
          <button class="stepbtn" onclick="nudge('max',5,0)">+</button>
          <input id="n_max" type="number" min="60" max="255" step="1" value="185" onchange="syncP('max',this.value)">
        </div>
        <div class="prow">
          <div class="plbl"><b>Kp</b><small>def: 0.025</small></div>
          <button class="stepbtn" onclick="nudge('kp',-0.002,3)">&minus;</button>
          <input id="s_kp" type="range" min="0" max="0.15" step="0.001" value="0.025" oninput="syncP('kp',this.value)">
          <button class="stepbtn" onclick="nudge('kp',0.002,3)">+</button>
          <input id="n_kp" type="number" min="0" max="0.15" step="0.001" value="0.025" onchange="syncP('kp',this.value)">
        </div>
        <div class="prow">
          <div class="plbl"><b>Ki</b><small>def: 0.0000</small></div>
          <button class="stepbtn" onclick="nudge('ki',-0.0005,4)">&minus;</button>
          <input id="s_ki" type="range" min="0" max="0.05" step="0.0005" value="0.0000" oninput="syncP('ki',this.value)">
          <button class="stepbtn" onclick="nudge('ki',0.0005,4)">+</button>
          <input id="n_ki" type="number" min="0" max="0.05" step="0.0005" value="0.0000" onchange="syncP('ki',this.value)">
        </div>
        <div class="prow">
          <div class="plbl"><b>Kd</b><small>def: 0.180</small></div>
          <button class="stepbtn" onclick="nudge('kd',-0.01,3)">&minus;</button>
          <input id="s_kd" type="range" min="0" max="1.2" step="0.005" value="0.180" oninput="syncP('kd',this.value)">
          <button class="stepbtn" onclick="nudge('kd',0.01,3)">+</button>
          <input id="n_kd" type="number" min="0" max="1.2" step="0.005" value="0.180" onchange="syncP('kd',this.value)">
        </div>
      </div>
    </div>
  </div>

  <!-- 6. LIVE TERMINAL -->
  <div class="card full">
    <div class="chdr"><span>LIVE BOT TERMINAL (MIRRORED ON SERIAL)</span></div>
    <div id="termBox" class="term">Waiting for logs...</div>
  </div>

</div>

<script>
const $ = id => document.getElementById(id);
const PINS = [23,13,19,18,17,16,4,15];
// Exact same order as BotState enum in Config.h
const STATES = [
  'IDLE','CALIB_IMU','CALIB_IR','PID_RUN','CENTER_LINE',
  'PID_180','PID_SEARCH','JUNC_ADV','JUNC_WAIT','JUNC_TURN',
  'TURN_TEST','DIST_TEST','E-STOP','JUNC_POS','JUNC_SWEEP'
];
const HIST_LEN = 40;
const irHist = Array.from({length:8}, () => Array(HIST_LEN).fill(0));
const errHist = Array(60).fill(0);

let lastParamRev = -1;
let lastLogRev   = -1;
let lineMode = 0;
let pTimer = null;

const irGrid = $('irGrid');
PINS.forEach((p, i) => {
  irGrid.innerHTML += `<div class="irtile">
    <div class="irtop"><span>S${i}(P${p})</span><b id="irv${i}" style="color:var(--cyan)">0</b></div>
    <canvas class="irc" id="irc${i}" width="120" height="36"></canvas>
    <div class="irsub" id="irm${i}">0 / 2500</div>
  </div>`;
});

function cmd(c, v=0) { fetch(`/api/cmd?c=${c}&v=${v}`).catch(()=>{}); }
function clearFlash() { if (confirm('Erase saved PID values, polarity AND maze path?')) cmd('clear_nvs'); }
function clearPath() { if (confirm('Erase the saved maze path?')) cmd('clear_path'); }

// Global Emergency Stop Keybind: 'e' / 'E' (works even when a slider/number box is focused)
document.addEventListener('keydown', e => {
  if (!e.repeat && (e.key === 'e' || e.key === 'E') && !e.ctrlKey && !e.metaKey && !e.altKey) {
    e.preventDefault();
    cmd('estop');
    const b = $('estopBtn');
    if (b) {
      b.classList.add('flash');
      setTimeout(() => b.classList.remove('flash'), 220);
    }
  }
});

function sendFlags() {
  const q = `ir=${$('t_ir').checked?1:0}&imu=${$('t_imu').checked?1:0}&enc=${$('t_enc').checked?1:0}&mtr=${$('t_mtr').checked?1:0}&led=${$('t_led').checked?1:0}`;
  fetch('/api/flags?' + q).catch(()=>{});
}

function toggleLineMode() { lineMode = lineMode ? 0 : 1; pushParams(); }

function setParamUI(p) {
  $('s_base').value = $('n_base').value = p.base;
  $('s_max').value  = $('n_max').value  = p.max;
  $('s_kp').value   = $('n_kp').value   = Number(p.kp).toFixed(3);
  $('s_ki').value   = $('n_ki').value   = Number(p.ki).toFixed(4);
  $('s_kd').value   = $('n_kd').value   = Number(p.kd).toFixed(3);
}

function syncP(k, val) {
  const s = $('s_' + k), n = $('n_' + k);
  let v = parseFloat(val);
  if (isNaN(v)) return;
  v = Math.max(parseFloat(s.min), Math.min(parseFloat(s.max), v));
  s.value = v;
  if (document.activeElement !== n) {
    n.value = (k === 'ki') ? v.toFixed(4) : ((k === 'kp' || k === 'kd') ? v.toFixed(3) : Math.round(v));
  }
  clearTimeout(pTimer);
  pTimer = setTimeout(pushParams, 50);
}

function nudge(k, delta, decimals) {
  const s = $('s_' + k), n = $('n_' + k);
  let v = parseFloat(n.value || s.value) + delta;
  v = Math.max(parseFloat(s.min), Math.min(parseFloat(s.max), v));
  const formatted = decimals > 0 ? v.toFixed(decimals) : Math.round(v);
  s.value = formatted; n.value = formatted;
  pushParams();
}

function pushParams() {
  const q = `kp=${$('n_kp').value}&ki=${$('n_ki').value}&kd=${$('n_kd').value}&base=${$('n_base').value}&max=${$('n_max').value}&lm=${lineMode}`;
  fetch('/api/params?' + q).catch(()=>{});
}

function wrap180(deg) {
  let y = ((deg + 180) % 360 + 360) % 360 - 180;
  return (y === -180 && deg > 0) ? 180 : y;
}

function drawCompass(yaw) {
  const c = $('compass'), ctx = c.getContext('2d');
  const cx = 90, cy = 90, r = 74;
  ctx.clearRect(0, 0, 180, 180);
  ctx.strokeStyle = '#253152'; ctx.lineWidth = 3;
  ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI*2); ctx.stroke();

  ctx.fillStyle = '#c9d6f0'; ctx.font = 'bold 12px monospace'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText('0°', cx, cy - r + 18);
  ctx.fillText('+90°', cx + r - 22, cy);
  ctx.fillText('-90°', cx - r + 22, cy);
  ctx.fillText('±180°', cx, cy + r - 18);

  const nRad = (yaw - 90) * Math.PI / 180;
  ctx.strokeStyle = '#ff3b5c'; ctx.lineWidth = 3.5;
  ctx.beginPath();
  ctx.moveTo(cx - 14*Math.cos(nRad), cy - 14*Math.sin(nRad));
  ctx.lineTo(cx + (r - 20)*Math.cos(nRad), cy + (r - 20)*Math.sin(nRad));
  ctx.stroke();

  ctx.fillStyle = '#00e5ff';
  ctx.beginPath(); ctx.arc(cx + (r - 20)*Math.cos(nRad), cy + (r - 20)*Math.sin(nRad), 4.5, 0, Math.PI*2); ctx.fill();
}

function drawSpark(id, arr, maxY, color, midZero=false) {
  const c = $(id), ctx = c.getContext('2d');
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);
  ctx.strokeStyle = '#253152'; ctx.lineWidth = 1;
  ctx.setLineDash([4, 4]);
  ctx.beginPath(); ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2); ctx.stroke();
  ctx.setLineDash([]);
  ctx.strokeStyle = color; ctx.lineWidth = 2;
  ctx.beginPath();
  for (let i = 0; i < arr.length; i++) {
    const x = (i / (arr.length - 1)) * w;
    let norm = midZero ? (0.5 - (arr[i] / (2 * maxY))) : (1 - (arr[i] / maxY));
    norm = Math.max(0.06, Math.min(0.94, norm));
    const y = norm * h;
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

function setMotorBar(id, pwm) {
  const el = $(id), pct = Math.min(50, Math.abs(pwm) * 50 / 255);
  if (pwm >= 0) { el.style.left = '50%'; el.style.width = pct + '%'; el.style.background = '#00e5ff'; }
  else          { el.style.left = (50 - pct) + '%'; el.style.width = pct + '%'; el.style.background = '#ff3b5c'; }
}

function fetchLogs() {
  fetch('/api/logs').then(r => r.json()).then(d => {
    const box = $('termBox');
    box.innerHTML = d.logs.map(l => `<div>${l}</div>`).join('');
    box.scrollTop = box.scrollHeight;
  }).catch(()=>{});
}

function setJBadge(id, on, cls) {
  const el = $(id);
  el.className = 'pill' + (on ? (' ' + cls) : '');
  el.style.opacity = on ? '1' : '0.3';
}

function drawMaze(d) {
  const replay = d.mm === 1;
  const idle = d.st === 0 || d.st === 12;
  $('mExp').className = replay ? 'btn-sec' : 'on';
  $('mRep').className = replay ? 'on' : 'btn-sec';
  ['mExp', 'mRep', 'mClr'].forEach(id => $(id).disabled = !idle);
  $('mInfo').textContent = replay ? `REPLAY ${d.ridx} / ${d.plen}` : `EXPLORE, ${d.plen} moves`;
  const cut = s => s.length >= 47 ? ' ...' : '';
  $('pRaw').textContent = d.praw ? d.praw + cut(d.praw) : '--';
  $('pSol').innerHTML = d.psol ? [...d.psol].map((m, i) => {
    const c = !replay ? '' : (i < d.ridx ? 'done' : (i === d.ridx ? 'next' : ''));
    return `<span class="${c}">${m}</span>`;
  }).join('') + cut(d.psol) : '--';
}

let polling = false;
function poll() {
  if (polling) return;   // slow Wi-Fi par requests jama na hon
  polling = true;
  const ctl = new AbortController();
  const killer = setTimeout(() => ctl.abort(), 1500);
  fetch('/api/state', {signal: ctl.signal}).then(r => r.json()).then(d => {
    drawMaze(d);
    const sp = $('stPill');
    sp.textContent = STATES[d.st] || 'IDLE';
    sp.className = 'pill ' + (d.st === 12 ? 'err' : ((d.st === 3 || d.st === 4) ? 'cal' : (((d.st >= 5 && d.st <= 9) || d.st === 13 || d.st === 14) ? 'raw' : '')));
    $('hzPill').textContent = d.hz + ' Hz';
    $('statusMsg').textContent = d.msg;
    $('lastTestMsg').textContent = d.tmsg || 'Last Test: --';

    const ldB = $('lineDetBadge');
    ldB.textContent = d.ldet ? 'LINE DETECTED' : 'NO LINE';
    ldB.className = 'pill ' + (d.ldet ? 'cal' : 'err');

    const irB = $('irBadge');
    irB.textContent = d.irc ? 'CALIBRATED' : 'RAW';
    irB.className = 'pill ' + (d.irc ? 'cal' : 'raw');

    const imuB = $('imuBadge');
    imuB.textContent = !d.imuf ? 'NOT FOUND' : (d.imuc ? 'CALIBRATED' : 'RAW');
    imuB.className = 'pill ' + (!d.imuf ? 'err' : (d.imuc ? 'cal' : 'raw'));

    const nvsB = $('nvsBadge');
    nvsB.textContent = d.nvs ? 'FLASH SAVED' : 'CODE DEFAULTS';
    nvsB.className = 'pill ' + (d.nvs ? 'cal' : '');

    $('t_ir').checked  = !!d.fl[0];
    $('t_imu').checked = !!d.fl[1];
    $('t_enc').checked = !!d.fl[2];
    $('t_mtr').checked = !!d.fl[3];
    $('t_led').checked = !!d.fl[4];
    lineMode = d.p.lm;
    $('lineBtn').textContent = lineMode ? 'BLACK LINE' : 'WHITE LINE';

    if (d.prev !== lastParamRev) { lastParamRev = d.prev; setParamUI(d.p); }
    if (d.logrev !== lastLogRev) { lastLogRev = d.logrev; fetchLogs(); }

    $('irPos').textContent = d.pos;
    $('irErr').textContent = (d.err >= 0 ? '+' : '') + d.err;
    $('posDot').style.left = (d.pos * 100 / 7000) + '%';
    const irMaxY = d.irc ? 1000 : 2500;
    const irCol = d.irc ? '#00e5ff' : '#ffb300';
    for (let i = 0; i < 8; i++) {
      irHist[i].push(d.ir[i]); irHist[i].shift();
      $('irv' + i).textContent = d.ir[i];
      $('irm' + i).textContent = `${d.imn[i]} / ${d.imx[i]}`;
      drawSpark('irc' + i, irHist[i], irMaxY, irCol, false);
    }

    const jtEl = $('jType');
    jtEl.textContent = d.jt || '--';
    jtEl.style.color = (d.jt === 'FALSE') ? 'var(--red)' : ((d.jt === 'FINISH') ? 'var(--green)' : 'var(--cyan)');
    $('jMove').textContent = d.jm || '--';
    const jpEl = $('jPhase');
    jpEl.textContent = d.jp || '--';
    jpEl.className = 'pill ' + (d.jp === 'FAILED' ? 'err' : (d.jp === 'RESUMED' ? 'cal' : ((d.jp && d.jp !== '--') ? 'raw' : '')));
    $('jHits').textContent = `Sweep Hits L: ${d.jhl} | R: ${d.jhr}`;
    const jvEl = $('jVerdict');
    jvEl.textContent = d.jv || '--';
    jvEl.className = 'pill ' + (d.jv === 'CONFIDENT' ? 'cal' : (d.jv === 'UNSURE' ? 'raw' : (d.jv === 'REJECT' ? 'err' : '')));
    const jswEl = $('jSweepUsed');
    jswEl.textContent = d.jsw ? 'SWEEP' : 'NO SWEEP';
    jswEl.className = 'pill ' + (d.jsw ? 'raw' : '');
    $('jCnt').textContent = `${d.jn} / ${d.jf}`;
    $('jConfCnts').textContent = `C:${d.jcc} U:${d.juc} R:${d.jrc}`;
    $('jCandInfo').textContent = `L:${d.cfl}% R:${d.cfr}% | W:${d.cw.toFixed(1)}mm | Inv:${d.ci}`;
    setJBadge('jRawL', !!(d.jr & 1), 'raw');
    setJBadge('jRawR', !!(d.jr & 2), 'raw');
    setJBadge('jConfL', !!(d.jc & 1), 'cal');
    setJBadge('jConfR', !!(d.jc & 2), 'cal');
    setJBadge('jConfS', !!(d.jc & 4), 'cal');
    setJBadge('jConfF', !!(d.jc & 8), 'cal');
    const advPct = Math.max(0, Math.min(100, (d.jadv / d.s2a) * 100));
    $('jAdvBar').style.width = advPct.toFixed(1) + '%';
    $('jAdvTxt').textContent = `${d.jadv.toFixed(1)} / ${d.s2a} mm`;

    const y180 = wrap180(d.yaw);
    $('yawVal').textContent = (y180 >= 0 ? '+' : '') + y180.toFixed(1) + '°';
    $('gzVal').textContent  = (d.gz >= 0 ? '+' : '') + d.gz.toFixed(1) + ' dps';
    drawCompass(y180);

    $('velMM').textContent = d.vavg.toFixed(1);
    $('velCM').textContent = (d.vavg / 10).toFixed(1);
    $('pwmTxt').textContent = `${d.pwml} / ${d.pwmr}`;
    $('pwmL').textContent = d.pwml;
    $('pwmR').textContent = d.pwmr;
    setMotorBar('barL', d.pwml); setMotorBar('barR', d.pwmr);
    $('pidTerms').textContent = `P:${d.pt.toFixed(1)} I:${d.it.toFixed(1)} D:${d.dt.toFixed(1)}`;

    errHist.push(d.err); errHist.shift();
    drawSpark('errChart', errHist, 3500, '#9b7bff', true);

    $('distL').textContent = d.dl.toFixed(1);
    $('distR').textContent = d.dr.toFixed(1);
    $('distAvg').textContent = d.da.toFixed(1);
    $('tkL').textContent = d.el + ' tk';
    $('tkR').textContent = d.er + ' tk';
    const diff = d.dl - d.dr;
    $('distDiff').textContent = 'Diff: ' + (diff >= 0 ? '+' : '') + diff.toFixed(1);
  }).catch(() => {
    $('hzPill').textContent = 'OFFLINE';
  }).finally(() => {
    clearTimeout(killer);
    polling = false;
  });
}

drawCompass(0);
drawSpark('errChart', errHist, 3500, '#9b7bff', true);
setInterval(poll, 120);
poll();
</script>
</body>
</html>
)rawliteral";

static void handleRoot() { _dashServer.send_P(200, "text/html", DASH_HTML); }

// Escape JSON string contents into a destination buffer (with null terminator).
static void jsonEscape(const char *s, char *out, size_t outSize) {
    if (outSize == 0) return;
    size_t j = 0;
    for (size_t i = 0; s && s[i] && j + 2 < outSize; i++) {
        char c = s[i];
        if (c == '"' || c == '\\') out[j++] = '\\';
        if ((unsigned char)c < 0x20) {
            // Replace control chars with space (JSON-safety)
            c = ' ';
        }
        out[j++] = c;
    }
    out[j] = '\0';
}

static void handleState() {
    TelemetryData t;
    dashboardGetTelemetry(t);

    // Escape strings before embedding in JSON
    char escStatus[sizeof(t.statusMsg)  * 2 + 1];
    char escTest  [sizeof(t.lastTestMsg)* 2 + 1];
    char escJType [sizeof(t.juncType)   * 2 + 1];
    char escJMove [sizeof(t.juncMove)   * 2 + 1];
    char escJPhase[sizeof(t.juncPhase)  * 2 + 1];
    char escJVerd [sizeof(t.juncVerdict)* 2 + 1];
    char escPRaw  [sizeof(t.pathRaw)    * 2 + 1];
    char escPSol  [sizeof(t.pathSolved) * 2 + 1];
    jsonEscape(t.statusMsg,   escStatus, sizeof(escStatus));
    jsonEscape(t.lastTestMsg, escTest,   sizeof(escTest));
    jsonEscape(t.juncType,    escJType,  sizeof(escJType));
    jsonEscape(t.juncMove,    escJMove,  sizeof(escJMove));
    jsonEscape(t.juncPhase,   escJPhase, sizeof(escJPhase));
    jsonEscape(t.juncVerdict, escJVerd,  sizeof(escJVerd));
    jsonEscape(t.pathRaw,     escPRaw,   sizeof(escPRaw));
    jsonEscape(t.pathSolved,  escPSol,   sizeof(escPSol));

    int n = snprintf(_jsonBuf, sizeof(_jsonBuf),
        "{\"st\":%u,\"hz\":%u,\"irc\":%d,\"imuc\":%d,\"imuf\":%d,\"nvs\":%d,\"ldet\":%d,"
        "\"prev\":%u,\"logrev\":%u,"
        "\"ir\":[%u,%u,%u,%u,%u,%u,%u,%u],"
        "\"imn\":[%u,%u,%u,%u,%u,%u,%u,%u],"
        "\"imx\":[%u,%u,%u,%u,%u,%u,%u,%u],"
        "\"pos\":%u,\"err\":%d,\"yaw\":%.2f,\"gz\":%.2f,"
        "\"el\":%ld,\"er\":%ld,\"dl\":%.2f,\"dr\":%.2f,\"da\":%.2f,\"vavg\":%.1f,"
        "\"pwml\":%d,\"pwmr\":%d,\"pt\":%.2f,\"it\":%.2f,\"dt\":%.2f,"
        "\"fl\":[%d,%d,%d,%d,%d],"
        "\"p\":{\"kp\":%.4f,\"ki\":%.5f,\"kd\":%.4f,\"base\":%d,\"max\":%d,\"lm\":%u},"
        "\"msg\":\"%s\",\"tmsg\":\"%s\","
        "\"jt\":\"%s\",\"jm\":\"%s\",\"jp\":\"%s\","
        "\"jr\":%u,\"jc\":%u,\"jhl\":%u,\"jhr\":%u,\"jadv\":%.1f,\"jn\":%u,\"jf\":%u,"
        "\"jv\":\"%s\",\"cfl\":%u,\"cfr\":%u,\"cw\":%.1f,\"ci\":%u,\"jsw\":%d,"
        "\"jcc\":%u,\"juc\":%u,\"jrc\":%u,"
        "\"mm\":%u,\"plen\":%u,\"ridx\":%u,\"praw\":\"%s\",\"psol\":\"%s\",\"s2a\":%.0f}",
        t.state, t.loopHz,
        t.irCalibrated?1:0, t.imuCalibrated?1:0, t.imuFound?1:0,
        t.nvsSaved?1:0, t.lineDetected?1:0,
        t.paramRev, t.logRev,
        t.irVal[0], t.irVal[1], t.irVal[2], t.irVal[3], t.irVal[4], t.irVal[5], t.irVal[6], t.irVal[7],
        t.irMin[0], t.irMin[1], t.irMin[2], t.irMin[3], t.irMin[4], t.irMin[5], t.irMin[6], t.irMin[7],
        t.irMax[0], t.irMax[1], t.irMax[2], t.irMax[3], t.irMax[4], t.irMax[5], t.irMax[6], t.irMax[7],
        t.irPos, t.irErr, t.yawDeg, t.gyroZ,
        (long)t.encL, (long)t.encR, t.distL, t.distR, t.distAvg, t.velAvg,
        t.pwmL, t.pwmR, t.pTerm, t.iTerm, t.dTerm,
        t.flags.irOn?1:0, t.flags.imuOn?1:0, t.flags.encOn?1:0, t.flags.motorOn?1:0, t.flags.ledOn?1:0,
        t.params.kp, t.params.ki, t.params.kd, t.params.basePwm, t.params.maxPwm, t.params.lineMode,
        escStatus, escTest,
        escJType, escJMove, escJPhase,
        t.juncRaw, t.juncConf, t.sweepHitsL, t.sweepHitsR, t.juncAdvMm, t.juncCount, t.juncFalseCount,
        escJVerd, t.candFracL, t.candFracR, t.candWidthMm, t.candInvalidFrames,
        t.juncUsedSweep?1:0, t.juncConfCount, t.juncUnsureCount, t.juncRejectCount,
        t.mazeMode, t.pathLen, t.replayIdx, escPRaw, escPSol, (double)SENSOR_TO_AXLE_MM
    );
    if (n < 0 || (size_t)n >= sizeof(_jsonBuf)) {
        _dashServer.send(500, "text/plain", "JSON buffer overflow");
        return;
    }
    _dashServer.send(200, "application/json", _jsonBuf);
}

static void handleLogs() {
    String json;
    dashboardBuildLogsJson(json);
    _dashServer.send(200, "application/json", json);
}

static void handleCmd() {
    String c = _dashServer.arg("c");
    float  v = _dashServer.hasArg("v") ? _dashServer.arg("v").toFloat() : 0.0f;
    BotCommand cmd = {};
    cmd.value = v;

    if      (c == "run_pid")   cmd.type = CMD_RUN_PID;
    else if (c == "center")    cmd.type = CMD_CENTER_LINE;
    else if (c == "estop")     cmd.type = CMD_ESTOP;
    else if (c == "cal_imu")   cmd.type = CMD_CALIB_IMU;
    else if (c == "cal_ir")    cmd.type = CMD_CALIB_IR;
    else if (c == "cal_both")  cmd.type = CMD_CALIB_BOTH;
    else if (c == "zero_yaw")  cmd.type = CMD_ZERO_YAW;
    else if (c == "zero_enc")  cmd.type = CMD_ZERO_ENC;
    else if (c == "turn")      cmd.type = CMD_TURN;
    else if (c == "dist")      cmd.type = CMD_DIST;
    else if (c == "save_nvs")  cmd.type = CMD_SAVE_NVS;
    else if (c == "reset_nvs") cmd.type = CMD_RESET_NVS;
    else if (c == "clear_nvs") cmd.type = CMD_CLEAR_NVS;
    else if (c == "set_mode")   cmd.type = CMD_SET_MAZE_MODE;   // v: 0=explore, 1=replay
    else if (c == "clear_path") cmd.type = CMD_CLEAR_PATH;

    if (cmd.type != CMD_NONE) dashboardPushCommand(cmd);
    _dashServer.send(200, "text/plain", "OK");
}

static void handleFlags() {
    BotCommand cmd = {};
    cmd.type = CMD_SET_FLAGS;
    cmd.flags.irOn    = _dashServer.arg("ir").toInt() != 0;
    cmd.flags.imuOn   = _dashServer.arg("imu").toInt() != 0;
    cmd.flags.encOn   = _dashServer.arg("enc").toInt() != 0;
    cmd.flags.motorOn = _dashServer.arg("mtr").toInt() != 0;
    cmd.flags.ledOn   = _dashServer.arg("led").toInt() != 0;
    dashboardPushCommand(cmd);
    _dashServer.send(200, "text/plain", "OK");
}

static void handleParams() {
    BotCommand cmd = {};
    cmd.type = CMD_SET_PARAMS;
    cmd.params.kp       = _dashServer.arg("kp").toFloat();
    cmd.params.ki       = _dashServer.arg("ki").toFloat();
    cmd.params.kd       = _dashServer.arg("kd").toFloat();
    cmd.params.basePwm  = (int16_t)_dashServer.arg("base").toInt();
    cmd.params.maxPwm   = (int16_t)_dashServer.arg("max").toInt();
    cmd.params.lineMode = (uint8_t)_dashServer.arg("lm").toInt();
    dashboardPushCommand(cmd);
    _dashServer.send(200, "text/plain", "OK");
}

static void dashboardTask(void *pv) {
    for (;;) {
        _dashServer.handleClient();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

inline void dashboardBegin() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);

    _dashServer.on("/",           handleRoot);
    _dashServer.on("/api/state",  handleState);
    _dashServer.on("/api/logs",   handleLogs);
    _dashServer.on("/api/cmd",    handleCmd);
    _dashServer.on("/api/flags",  handleFlags);
    _dashServer.on("/api/params", handleParams);
    _dashServer.begin();

    xTaskCreatePinnedToCore(dashboardTask, "DashTask", 8192, nullptr, 1, nullptr, 0);
}
#endif