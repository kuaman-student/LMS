#pragma once
#include "Config.h"

#if ENABLE_DASHBOARD
#include <WiFi.h>
#include <WebServer.h>

void dashboardPushCommand(const BotCommand &cmd);
void dashboardGetTelemetry(TelemetryData &out);
void dashboardBuildPathsJson(String &outJson);

static WebServer _dashServer(80);
static char _stateJsonBuf[1200];

static const char DASH_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>ProjectX Meshmerize Console</title>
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
.timerbox{display:flex;align-items:center;gap:6px;background:#0d1324;border:1px solid var(--bdr);border-radius:8px;padding:3px 8px}
.tval{font-size:16px;font-weight:800;color:var(--amber);min-width:68px;text-align:center}
.seg{display:inline-flex;background:#0b0f1b;border:1px solid var(--bdr);border-radius:7px;padding:2px;gap:2px}
.seg button{padding:5px 10px;font-size:11px;background:transparent;color:var(--muted);border-radius:5px}
.seg button.active{background:var(--cyan);color:#07090f}
.seg button.active.act-run{background:var(--green);color:#07090f}
.seg button.active.purp{background:var(--purp);color:#07090f}
.top-btns{display:flex;gap:5px;align-items:center;flex-wrap:wrap}
.grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:7px;max-width:1540px;margin:0 auto}
.full{grid-column:1/-1}
.card{background:var(--card);border:1px solid var(--bdr);border-radius:10px;padding:8px 9px;display:flex;flex-direction:column;justify-content:space-between}
.chdr{display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;font-size:11.5px;font-weight:700;color:#c9d6f0;gap:6px}
button{border:none;border-radius:6px;padding:6px 9px;font-weight:700;font-size:11px;cursor:pointer;color:#07090f;background:var(--cyan);white-space:nowrap}
button:active{opacity:.75}
.btn-stop{background:var(--red);color:#fff;font-size:12px}
.btn-start{background:var(--green);color:#07090f;font-size:12px}
.btn-sec{background:#1f2842;color:var(--txt)}
.btn-purp{background:var(--purp);color:#07090f}
.btn-amb{background:var(--amber);color:#07090f}
.btn-danger{background:#3b1220;color:#ff6b84;border:1px solid #6b1d33}
.row{display:flex;flex-wrap:wrap;gap:5px;margin-top:5px}
.row button{flex:1;min-width:58px}
.statbox{background:#0a0e1a;border:1px solid var(--bdr);border-radius:6px;padding:5px 8px;font-size:11px;color:#b8c7e6;margin-top:6px}
.statbox.errbox{background:#300c16;border-color:#80203a;color:#ff8097;font-weight:700}
.sub{font-size:10px;color:var(--muted)}
.kv{display:grid;grid-template-columns:repeat(3,1fr);gap:5px;text-align:center}
.kv div{background:#0a0e1a;border:1px solid var(--bdr);border-radius:7px;padding:4px 3px}
.kv b{display:block;font-size:13px;color:var(--cyan);line-height:1.2}
.compwrap{display:flex;align-items:center;justify-content:space-between;gap:8px}
#compass{width:104px;height:104px;flex-shrink:0}
.mbar-wrap{margin:4px 0}
.mbar-bg{position:relative;height:9px;background:#161d30;border-radius:5px;overflow:hidden}
.mbar-mid{position:absolute;left:50%;top:0;bottom:0;width:2px;background:#445275}
.mbar-fill{position:absolute;top:0;bottom:0;background:var(--cyan)}
.irgrid{display:grid;grid-template-columns:repeat(8,minmax(0,1fr));gap:5px;margin-top:4px}
.irtile{background:#090c16;border:1px solid #1b2238;border-radius:6px;padding:4px 5px}
.irtop{display:flex;justify-content:space-between;font-size:10px;margin-bottom:2px}
canvas.irc{width:100%;height:32px;display:block}
.posbar{position:relative;height:7px;background:#182036;border-radius:99px;margin:2px 0 4px}
.posdot{position:absolute;top:-2.5px;width:12px;height:12px;border-radius:50%;background:var(--cyan);transform:translateX(-50%);left:50%}
.pidlist{display:flex;flex-direction:column;gap:4px}
.prow{background:#0b0f1b;border:1px solid #1a2238;border-radius:6px;padding:3px 6px;display:grid;grid-template-columns:68px 1fr 56px;align-items:center;gap:6px;font-size:11px}
input[type=range]{width:100%;accent-color:var(--cyan);margin:0;height:15px}
input[type=number]{width:100%;background:#070a13;border:1px solid #2b3657;color:var(--cyan);border-radius:5px;padding:2px;font-size:11px;font-weight:700;text-align:center}
.path-split{display:grid;grid-template-columns:1fr 1fr 290px;gap:8px}
.pseq{background:#090c16;border:1px solid var(--bdr);border-radius:6px;padding:6px 8px;font-size:13px;font-weight:800;letter-spacing:2px;color:var(--cyan);word-break:break-all;min-height:30px;margin-bottom:6px}
.pseq.opt{color:var(--green)}
.tblwrap{max-height:190px;overflow-y:auto;border:1px solid var(--bdr);border-radius:6px;background:#090c16}
table{width:100%;border-collapse:collapse;font-size:11px}
th,td{padding:4px 6px;text-align:center;border-bottom:1px solid #161d30}
th{position:sticky;top:0;background:#131a2e;color:var(--muted);font-size:10px}
tr.cur-step{background:#0e382b;color:var(--green);font-weight:700}
#mapCanvas{width:100%;height:230px;background:#070a12;border:1px solid var(--bdr);border-radius:8px;display:block}
.trow{display:flex;justify-content:space-between;align-items:center;background:#0b0f1b;border:1px solid var(--bdr);border-radius:7px;padding:4px 7px;margin-bottom:5px;font-size:11px}
@media(max-width:1100px){
  .grid{grid-template-columns:repeat(2,minmax(0,1fr))}
  .irgrid{grid-template-columns:repeat(4,minmax(0,1fr))}
  .path-split{grid-template-columns:1fr 1fr}
  .map-pane{grid-column:1/-1}
}
@media(max-width:650px){
  .grid,.path-split{grid-template-columns:1fr}
  .irgrid{grid-template-columns:repeat(2,minmax(0,1fr))}
}
</style>
</head>
<body>

<div class="topbar">
  <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap">
    <span class="brand">PROJECTX MESHMERIZE</span>
    <span id="stPill" class="pill">IDLE</span>
    <span id="hzPill" class="pill" style="color:var(--muted)">0 Hz</span>
    <div class="seg" title="Switch Dry Run / Actual Run">
      <button id="mDry" class="active" onclick="cmd('mode',0)">DRY RUN</button>
      <button id="mAct" onclick="cmd('mode',1)">ACTUAL RUN</button>
    </div>
  </div>

  <div class="top-btns">
    <div class="timerbox">
      <span class="sub" id="tLimit">180s</span>
      <span id="timerVal" class="tval">00:00.0</span>
      <button class="btn-sec" style="padding:3px 7px;font-size:10px" onclick="cmd('rst_tmr')">Reset</button>
    </div>
    <button class="btn-start" onclick="cmd('start')">START</button>
    <button class="btn-stop"  onclick="cmd('estop')">E-STOP</button>
  </div>
</div>

<div class="grid">

  <!-- 1. ALGORITHM / PID TOGGLES, OPTIMIZE & PATH ACTIONS -->
  <div class="card">
    <div>
      <div class="chdr">
        <span>SOLVER, PID &amp; PATH CONTROLS</span>
        <span class="sub">P5: 1xCal 2xDry 3xAct</span>
      </div>

      <div class="trow">
        <span><b>Controller</b> <small class="sub">(Auto-clears path)</small></span>
        <div class="seg">
          <button id="pNorm" class="active" onclick="switchMode('pid_mode',0)">Normal PID</button>
          <button id="pCasc" onclick="switchMode('pid_mode',1)">Cascade PID</button>
        </div>
      </div>

      <div class="trow">
        <span><b>Maze Algo</b> <small class="sub">(Auto-clears path)</small></span>
        <div class="seg">
          <button id="aLsrb" class="active" onclick="switchMode('algo',0)">LSRB</button>
          <button id="aDijk" onclick="switchMode('algo',1)">Dijkstra</button>
        </div>
      </div>

      <div class="row">
        <button class="btn-purp" onclick="cmd('cal_both')">Calib Both</button>
        <button class="btn-amb"  onclick="cmd('optimize')">Optimize Path</button>
        <button class="btn-danger" onclick="cmd('rst_path')">Reset Path</button>
      </div>
      <div class="row">
        <button id="ledBtn" class="btn-sec" onclick="cmd('led')">Red LED: OFF</button>
        <button class="btn-sec" onclick="cmd('save_nvs')">Save Gains</button>
        <button class="btn-sec" onclick="cmd('clr_nvs')">Clear Gains</button>
      </div>
    </div>
    <div id="statusMsg" class="statbox">Ready. Select Dry Run or Actual Run &amp; press START.</div>
  </div>

  <!-- 2. IMU COMPASS, ENCODERS & LIVE VELOCITY -->
  <div class="card">
    <div>
      <div class="chdr">
        <span>IMU COMPASS &amp; ENCODER TELEMETRY</span>
        <div>
          <span id="imuBadge" class="pill raw">IMU RAW</span>
          <span id="irBadge" class="pill raw">IR RAW</span>
        </div>
      </div>
      <div class="compwrap">
        <canvas id="compass" width="180" height="180"></canvas>
        <div style="flex:1">
          <div class="kv" style="grid-template-columns:1fr 1fr">
            <div><span class="sub">YAW / HEAD</span><b id="yawVal">0.0&deg; (N)</b></div>
            <div><span class="sub">SPEED</span><b id="velVal">0 cm/s</b></div>
            <div><span class="sub">SEG DIST</span><b id="segDist">0 mm</b></div>
            <div><span class="sub">L / R (mm)</span><b id="lrDist">0 / 0</b></div>
          </div>
        </div>
      </div>
      <div class="mbar-wrap">
        <div class="sub" style="display:flex;justify-content:space-between"><span>Left PWM: <b id="pwmL" style="color:var(--cyan)">0</b></span><span>Right PWM: <b id="pwmR" style="color:var(--cyan)">0</b></span></div>
        <div class="mbar-bg"><div class="mbar-mid"></div><div id="barL" class="mbar-fill"></div></div>
        <div class="mbar-bg" style="margin-top:3px"><div class="mbar-mid"></div><div id="barR" class="mbar-fill"></div></div>
      </div>
    </div>
    <div class="sub" style="display:flex;justify-content:space-between;margin-top:4px">
      <span id="pidTerms">P:0.0 I:0.0 D:0.0</span>
      <span id="encTicks">Ticks: 0 / 0</span>
    </div>
  </div>

  <!-- 3. QUICK GAINS & SPEED SLIDERS -->
  <div class="card">
    <div>
      <div class="chdr">
        <span>GAINS &amp; RUN SPEEDS</span>
        <span id="nvsBadge" class="pill">DEFAULTS</span>
      </div>
      <div class="pidlist">
        <div class="prow"><span>Explore PWM</span><input id="s_exp" type="range" min="60" max="200" step="1" value="115" oninput="syncP('exp',this.value)"><input id="n_exp" type="number" min="60" max="200" value="115" onchange="syncP('exp',this.value)"></div>
        <div class="prow"><span>Sprint PWM</span><input id="s_spr" type="range" min="100" max="250" step="1" value="195" oninput="syncP('spr',this.value)"><input id="n_spr" type="number" min="100" max="250" value="195" onchange="syncP('spr',this.value)"></div>
        <div class="prow"><span>Max PWM</span><input id="s_max" type="range" min="120" max="255" step="1" value="235" oninput="syncP('max',this.value)"><input id="n_max" type="number" min="120" max="255" value="235" onchange="syncP('max',this.value)"></div>
        <div class="prow"><span>Kp</span><input id="s_kp" type="range" min="0" max="0.15" step="0.001" value="0.025" oninput="syncP('kp',this.value)"><input id="n_kp" type="number" step="0.001" value="0.025" onchange="syncP('kp',this.value)"></div>
        <div class="prow"><span>Ki</span><input id="s_ki" type="range" min="0" max="0.05" step="0.0005" value="0.0000" oninput="syncP('ki',this.value)"><input id="n_ki" type="number" step="0.0005" value="0.0000" onchange="syncP('ki',this.value)"></div>
        <div class="prow"><span>Kd</span><input id="s_kd" type="range" min="0" max="1.2" step="0.005" value="0.180" oninput="syncP('kd',this.value)"><input id="n_kd" type="number" step="0.005" value="0.180" onchange="syncP('kd',this.value)"></div>
      </div>
    </div>
    <div class="sub" style="margin-top:4px;text-align:right">Dry Run = Explore PWM | Actual Run = Sprint PWM</div>
  </div>

  <!-- 4. 8-CH IR ARRAY LIVE GRAPHS -->
  <div class="card full">
    <div class="chdr" style="margin-bottom:2px">
      <span>POLOLU QTRX-8RC (LIVE WAVEFORMS)</span>
      <span style="font-size:11px">Pos: <b id="irPos" style="color:var(--cyan)">3500</b> | Err: <b id="irErr" style="color:var(--purp)">0</b></span>
    </div>
    <div class="posbar"><div id="posDot" class="posdot"></div></div>
    <div id="irGrid" class="irgrid"></div>
  </div>

  <!-- 5. DRY RUN PATHS, OPTIMIZED SHORTEST PATH & LIVE 2D MAZE MAP -->
  <div class="card full">
    <div class="chdr">
      <span>MAZE PATH EXPLORATION &amp; SHORTEST PATH OPTIMIZER</span>
      <span id="pathSummary" class="pill">Raw: 0 steps | Opt: 0 steps</span>
    </div>

    <div class="path-split">
      <div>
        <div class="sub" style="margin-bottom:3px">RAW DRY RUN SEQUENCE (<span id="rawDistTot">0</span> mm)</div>
        <div id="rawSeq" class="pseq">--</div>
        <div class="tblwrap">
          <table>
            <thead><tr><th>#</th><th>Turn</th><th>Dir (Angle)</th><th>Dist (mm)</th></tr></thead>
            <tbody id="rawTbl"><tr><td colspan="4" style="color:var(--muted)">No dry run recorded yet</td></tr></tbody>
          </table>
        </div>
      </div>

      <div>
        <div class="sub" style="margin-bottom:3px">OPTIMIZED SHORTEST PATH (<span id="optDistTot">0</span> mm)</div>
        <div id="optSeq" class="pseq opt">--</div>
        <div class="tblwrap">
          <table>
            <thead><tr><th>#</th><th>Turn</th><th>Dir (Angle)</th><th>Dist (mm)</th></tr></thead>
            <tbody id="optTbl"><tr><td colspan="4" style="color:var(--muted)">Finish maze or click Optimize Path</td></tr></tbody>
          </table>
        </div>
      </div>

      <div class="map-pane">
        <div class="sub" style="margin-bottom:3px">2D ARENA MAP (Purple=Raw, Green=Optimized)</div>
        <canvas id="mapCanvas" width="320" height="230"></canvas>
      </div>
    </div>
  </div>

</div>

<script>
const $ = id => document.getElementById(id);
const PINS = [23,19,18,17,16,13,4,15];
const STATES = ['IDLE','CALIB_IMU','CALIB_IR','DRY_RUN','ACTUAL_RUN','FINISHED','E-STOP'];
const HEAD_TXT = ['N (0°)','E (+90°)','S (±180°)','W (-90°)'];
const HEAD_SHORT = ['N','E','S','W'];
const irHist = Array.from({length:8}, () => Array(36).fill(0));

let lastParamRev = -1;
let lastPathRev  = -1;
let curOptIdx    = 0;
let pTimer       = null;

const irGrid = $('irGrid');
PINS.forEach((p, i) => {
  irGrid.innerHTML += `<div class="irtile">
    <div class="irtop"><span>S${i}(P${p})</span><b id="irv${i}" style="color:var(--cyan)">0</b></div>
    <canvas class="irc" id="irc${i}" width="120" height="32"></canvas>
  </div>`;
});

function cmd(c, v=0) { fetch(`/api/cmd?c=${c}&v=${v}`).catch(()=>{}); }
function switchMode(c, v) { cmd(c, v); }

function setParamUI(p) {
  $('s_exp').value = $('n_exp').value = p.exp;
  $('s_spr').value = $('n_spr').value = p.spr;
  $('s_max').value = $('n_max').value = p.max;
  $('s_kp').value  = $('n_kp').value  = Number(p.kp).toFixed(3);
  $('s_ki').value  = $('n_ki').value  = Number(p.ki).toFixed(4);
  $('s_kd').value  = $('n_kd').value  = Number(p.kd).toFixed(3);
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

function pushParams() {
  const q = `kp=${$('n_kp').value}&ki=${$('n_ki').value}&kd=${$('n_kd').value}&exp=${$('n_exp').value}&spr=${$('n_spr').value}&max=${$('n_max').value}`;
  fetch('/api/params?' + q).catch(()=>{});
}

function fmtTime(ms) {
  const totSec = ms / 1000;
  const m = Math.floor(totSec / 60);
  const s = (totSec % 60).toFixed(1).padStart(4, '0');
  return `${String(m).padStart(2,'0')}:${s}`;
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
  ctx.fillText('180°', cx, cy + r - 18);

  const nRad = (yaw - 90) * Math.PI / 180;
  ctx.strokeStyle = '#ff3b5c'; ctx.lineWidth = 3.5;
  ctx.beginPath();
  ctx.moveTo(cx - 14*Math.cos(nRad), cy - 14*Math.sin(nRad));
  ctx.lineTo(cx + (r - 20)*Math.cos(nRad), cy + (r - 20)*Math.sin(nRad));
  ctx.stroke();

  ctx.fillStyle = '#00e5ff';
  ctx.beginPath(); ctx.arc(cx + (r - 20)*Math.cos(nRad), cy + (r - 20)*Math.sin(nRad), 4.5, 0, Math.PI*2); ctx.fill();
}

function drawSpark(id, arr, maxY, color) {
  const c = $(id), ctx = c.getContext('2d');
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);
  ctx.strokeStyle = color; ctx.lineWidth = 2;
  ctx.beginPath();
  for (let i = 0; i < arr.length; i++) {
    const x = (i / (arr.length - 1)) * w;
    const norm = Math.max(0.06, Math.min(0.94, 1 - (arr[i] / maxY)));
    const y = norm * h;
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

function setMotorBar(id, pwm) {
  const el = $(id);
  const pct = Math.min(50, Math.abs(pwm) * 50 / 255);
  if (pwm >= 0) {
    el.style.left = '50%'; el.style.width = pct + '%'; el.style.background = '#00e5ff';
  } else {
    el.style.left = (50 - pct) + '%'; el.style.width = pct + '%'; el.style.background = '#ff3b5c';
  }
}

function renderPaths(data) {
  const raw = data.raw || [];
  const opt = data.opt || [];

  $('rawSeq').textContent = raw.length ? raw.map(s => s.t).join(' → ') : '--';
  $('optSeq').textContent = opt.length ? opt.map(s => s.t).join(' → ') : '--';

  $('rawTbl').innerHTML = raw.length ? raw.map((s, i) =>
    `<tr><td>${i+1}</td><td><b>${s.t}</b></td><td>${HEAD_TXT[s.h] || 'N'}</td><td>${Math.round(s.d)}</td></tr>`
  ).join('') : '<tr><td colspan="4" style="color:var(--muted)">No dry run recorded yet</td></tr>';

  $('optTbl').innerHTML = opt.length ? opt.map((s, i) =>
    `<tr id="optRow${i}"><td>${i+1}</td><td><b style="color:var(--green)">${s.t}</b></td><td>${HEAD_TXT[s.h] || 'N'}</td><td>${Math.round(s.d)}</td></tr>`
  ).join('') : '<tr><td colspan="4" style="color:var(--muted)">Finish maze or click Optimize Path</td></tr>';

  drawMazeMap(raw, opt);
}

function drawMazeMap(raw, opt) {
  const c = $('mapCanvas'), ctx = c.getContext('2d');
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);

  ctx.strokeStyle = '#12182b'; ctx.lineWidth = 1;
  for (let gx = 0; gx < w; gx += 25) { ctx.beginPath(); ctx.moveTo(gx,0); ctx.lineTo(gx,h); ctx.stroke(); }
  for (let gy = 0; gy < h; gy += 25) { ctx.beginPath(); ctx.moveTo(0,gy); ctx.lineTo(w,gy); ctx.stroke(); }

  const pts = [{x:0, y:0}, ...raw, ...opt];
  if (pts.length <= 1) {
    ctx.fillStyle = '#55648a'; ctx.font = '11px monospace'; ctx.textAlign = 'center';
    ctx.fillText('Maze map will draw live during Dry Run', w/2, h/2);
    return;
  }

  let minX = 0, maxX = 0, minY = 0, maxY = 0;
  pts.forEach(p => {
    if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
    if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
  });

  const pad = 26;
  const spanX = Math.max(200, maxX - minX);
  const spanY = Math.max(200, maxY - minY);
  const scale = Math.min((w - 2*pad) / spanX, (h - 2*pad) / spanY);
  const offX = (w - spanX * scale) / 2 - minX * scale;
  const offY = (h - spanY * scale) / 2 + maxY * scale;
  const toCanvas = (x, y) => [offX + x * scale, offY - y * scale];

  if (raw.length > 0) {
    ctx.strokeStyle = '#9b7bff'; ctx.lineWidth = 3;
    ctx.beginPath();
    let [sx, sy] = toCanvas(0, 0);
    ctx.moveTo(sx, sy);
    raw.forEach(p => { const [px, py] = toCanvas(p.x, p.y); ctx.lineTo(px, py); });
    ctx.stroke();
  }

  if (opt.length > 0) {
    ctx.strokeStyle = '#00e676'; ctx.lineWidth = 4;
    ctx.beginPath();
    let [sx, sy] = toCanvas(0, 0);
    ctx.moveTo(sx, sy);
    opt.forEach(p => { const [px, py] = toCanvas(p.x, p.y); ctx.lineTo(px, py); });
    ctx.stroke();
  }

  const [stX, stY] = toCanvas(0, 0);
  ctx.fillStyle = '#00e5ff';
  ctx.beginPath(); ctx.arc(stX, stY, 5, 0, Math.PI*2); ctx.fill();

  const lastStep = (opt.length ? opt[opt.length - 1] : raw[raw.length - 1]);
  if (lastStep && lastStep.t === 'E') {
    const [ex, ey] = toCanvas(lastStep.x, lastStep.y);
    ctx.fillStyle = '#ff3b5c';
    ctx.fillRect(ex - 6, ey - 6, 12, 12);
  }
}

function fetchPaths() {
  fetch('/api/paths').then(r => r.json()).then(renderPaths).catch(()=>{});
}

function poll() {
  fetch('/api/state').then(r => r.json()).then(d => {
    const sp = $('stPill');
    sp.textContent = STATES[d.st] || 'IDLE';
    sp.className = 'pill ' + (d.st === 6 ? 'err' : ((d.st === 3 || d.st === 4 || d.st === 5) ? 'cal' : ''));
    $('hzPill').textContent = d.hz + ' Hz';

    $('mDry').className = (d.p.rm === 0) ? 'active' : '';
    $('mAct').className = (d.p.rm === 1) ? 'active act-run' : '';
    $('tLimit').textContent = (d.p.rm === 0) ? '180s' : '150s';

    $('pNorm').className = (d.p.pm === 0) ? 'active' : '';
    $('pCasc').className = (d.p.pm === 1) ? 'active purp' : '';
    $('aLsrb').className = (d.p.am === 0) ? 'active' : '';
    $('aDijk').className = (d.p.am === 1) ? 'active purp' : '';

    $('timerVal').textContent = fmtTime(d.tmr);

    const sb = $('statusMsg');
    sb.textContent = d.msg;
    sb.className = 'statbox' + (d.errf ? ' errbox' : '');

    const imuB = $('imuBadge');
    imuB.textContent = d.imuc ? 'IMU CAL' : 'IMU RAW';
    imuB.className = 'pill ' + (d.imuc ? 'cal' : 'raw');

    const irB = $('irBadge');
    irB.textContent = d.irc ? 'IR CAL' : 'IR RAW';
    irB.className = 'pill ' + (d.irc ? 'cal' : 'raw');

    $('ledBtn').textContent = 'Red LED: ' + (d.led ? 'ON' : 'OFF');
    $('ledBtn').style.background = d.led ? '#ff3b5c' : '#1f2842';

    const nvsB = $('nvsBadge');
    nvsB.textContent = d.nvs ? 'SAVED' : 'DEFAULTS';
    nvsB.className = 'pill ' + (d.nvs ? 'cal' : '');

    if (d.prev !== lastParamRev) {
      lastParamRev = d.prev;
      setParamUI(d.p);
    }

    $('yawVal').textContent = `${d.yaw >= 0 ? '+' : ''}${d.yaw.toFixed(1)}° (${HEAD_SHORT[d.hd] || 'N'})`;
    $('velVal').textContent = `${(d.vavg / 10).toFixed(1)} cm/s`;
    $('segDist').textContent = `${Math.round(d.seg)} mm`;
    $('lrDist').textContent = `${Math.round(d.dl)} / ${Math.round(d.dr)}`;
    $('pwmL').textContent = d.pwml;
    $('pwmR').textContent = d.pwmr;
    setMotorBar('barL', d.pwml); setMotorBar('barR', d.pwmr);
    $('pidTerms').textContent = `P:${d.pt.toFixed(1)} I:${d.it.toFixed(1)} D:${d.dt.toFixed(1)}`;
    $('encTicks').textContent = `Ticks: ${d.el} / ${d.er}`;
    drawCompass(d.yaw);

    $('irPos').textContent = d.pos;
    $('irErr').textContent = (d.err >= 0 ? '+' : '') + d.err;
    $('posDot').style.left = (d.pos * 100 / 7000) + '%';
    const irMaxY = d.irc ? 1000 : 2500;
    const irCol  = d.irc ? '#00e5ff' : '#ffb300';
    for (let i = 0; i < 8; i++) {
      irHist[i].push(d.ir[i]); irHist[i].shift();
      $('irv' + i).textContent = d.ir[i];
      drawSpark('irc' + i, irHist[i], irMaxY, irCol);
    }

    $('pathSummary').textContent = `Raw: ${d.rcnt} steps | Opt: ${d.ocnt} steps`;
    $('rawDistTot').textContent = Math.round(d.rmm);
    $('optDistTot').textContent = Math.round(d.omm);

    if (d.pthrev !== lastPathRev) {
      lastPathRev = d.pthrev;
      fetchPaths();
    }

    if (d.oidx !== curOptIdx) {
      const oldR = $('optRow' + curOptIdx);
      if (oldR) oldR.className = '';
      curOptIdx = d.oidx;
    }
    if (d.st === 4) {
      const curR = $('optRow' + d.oidx);
      if (curR) curR.className = 'cur-step';
    }
  }).catch(()=>{});
}

drawCompass(0);
setInterval(poll, 130);
poll();
fetchPaths();
</script>
</body>
</html>
)rawliteral";

static void handleRoot() {
    _dashServer.send_P(200, "text/html", DASH_HTML);
}

static void handleState() {
    TelemetryData t;
    dashboardGetTelemetry(t);
    snprintf(_stateJsonBuf, sizeof(_stateJsonBuf),
        "{\"st\":%u,\"hz\":%u,\"irc\":%d,\"imuc\":%d,\"imuf\":%d,\"nvs\":%d,\"hasp\":%d,\"led\":%d,\"errf\":%d,"
        "\"prev\":%u,\"pthrev\":%u,\"tmr\":%lu,\"trun\":%d,"
        "\"rcnt\":%u,\"ocnt\":%u,\"oidx\":%u,\"rmm\":%.1f,\"omm\":%.1f,\"seg\":%.1f,\"hd\":%d,"
        "\"ir\":[%u,%u,%u,%u,%u,%u,%u,%u],\"pos\":%u,\"err\":%d,\"yaw\":%.2f,\"gz\":%.2f,"
        "\"el\":%ld,\"er\":%ld,\"dl\":%.1f,\"dr\":%.1f,\"vavg\":%.1f,"
        "\"pwml\":%d,\"pwmr\":%d,\"pt\":%.2f,\"it\":%.2f,\"dt\":%.2f,"
        "\"p\":{\"kp\":%.4f,\"ki\":%.5f,\"kd\":%.4f,\"exp\":%d,\"spr\":%d,\"max\":%d,\"rm\":%u,\"pm\":%u,\"am\":%u},"
        "\"msg\":\"%s\"}",
        t.state, t.loopHz,
        t.irCalibrated?1:0, t.imuCalibrated?1:0, t.imuFound?1:0,
        t.nvsSaved?1:0, t.hasOptPath?1:0, t.ledOn?1:0, t.isError?1:0,
        t.paramRev, t.pathRev, (unsigned long)t.timerMs, t.timerRunning?1:0,
        t.rawCount, t.optCount, t.optIndex, t.rawTotalMm, t.optTotalMm, t.segDistMm, t.heading,
        t.irVal[0], t.irVal[1], t.irVal[2], t.irVal[3], t.irVal[4], t.irVal[5], t.irVal[6], t.irVal[7],
        t.irPos, t.irErr, t.yawDeg, t.gyroZ,
        (long)t.encL, (long)t.encR, t.distL, t.distR, t.velAvg,
        t.pwmL, t.pwmR, t.pTerm, t.iTerm, t.dTerm,
        t.params.kp, t.params.ki, t.params.kd, t.params.explorePwm, t.params.sprintPwm, t.params.maxPwm,
        t.params.runMode, t.params.pidMode, t.params.algoMode,
        t.statusMsg
    );
    _dashServer.send(200, "application/json", _stateJsonBuf);
}

static void handlePaths() {
    String json;
    dashboardBuildPathsJson(json);
    _dashServer.send(200, "application/json", json);
}

static void handleCmd() {
    String c = _dashServer.arg("c");
    int32_t v = _dashServer.hasArg("v") ? _dashServer.arg("v").toInt() : 0;
    BotCommand cmd = {};
    cmd.iVal = v;

    if      (c == "start")    cmd.type = CMD_START;
    else if (c == "estop")    cmd.type = CMD_ESTOP;
    else if (c == "cal_both") cmd.type = CMD_CALIB_BOTH;
    else if (c == "optimize") cmd.type = CMD_OPTIMIZE;
    else if (c == "rst_path") cmd.type = CMD_RESET_PATH;
    else if (c == "rst_tmr")  cmd.type = CMD_RESET_TIMER;
    else if (c == "mode")     cmd.type = CMD_SET_MODE;
    else if (c == "pid_mode") cmd.type = CMD_SET_PID_MODE;
    else if (c == "algo")     cmd.type = CMD_SET_ALGO_MODE;
    else if (c == "save_nvs") cmd.type = CMD_SAVE_NVS;
    else if (c == "clr_nvs")  cmd.type = CMD_CLEAR_NVS;
    else if (c == "led")      cmd.type = CMD_TOGGLE_LED;

    if (cmd.type != CMD_NONE) dashboardPushCommand(cmd);
    _dashServer.send(200, "text/plain", "OK");
}

static void handleParams() {
    BotCommand cmd = {};
    cmd.type = CMD_SET_PARAMS;
    cmd.params.kp         = _dashServer.arg("kp").toFloat();
    cmd.params.ki         = _dashServer.arg("ki").toFloat();
    cmd.params.kd         = _dashServer.arg("kd").toFloat();
    cmd.params.explorePwm = (int16_t)_dashServer.arg("exp").toInt();
    cmd.params.sprintPwm  = (int16_t)_dashServer.arg("spr").toInt();
    cmd.params.maxPwm     = (int16_t)_dashServer.arg("max").toInt();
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
    _dashServer.on("/api/paths",  handlePaths);
    _dashServer.on("/api/cmd",    handleCmd);
    _dashServer.on("/api/params", handleParams);
    _dashServer.begin();

    xTaskCreatePinnedToCore(dashboardTask, "DashTask", 8192, nullptr, 1, nullptr, 0);

    Serial.printf("Meshmerize Dashboard -> http://%s (SSID: %s | PASS: %s)\n",
                  WiFi.softAPIP().toString().c_str(), WIFI_AP_SSID, WIFI_AP_PASS);
}
#endif