#pragma once
#include "Config.h"

#if ENABLE_DASHBOARD
#include <WiFi.h>
#include <WebServer.h>

// Callbacks provided by main.cpp for thread-safe Core 0 <-> Core 1 sync
void dashboardPushCommand(const BotCommand &cmd);
void dashboardGetTelemetry(TelemetryData &out);

static WebServer _dashServer(80);
static char _jsonBuf[1400];

static const char DASH_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>ProjectX PID Tuner</title>
<style>
:root{--bg:#07090f;--card:#101422;--bdr:#1f2740;--txt:#e6edf7;--muted:#8896b3;--cyan:#00e5ff;--purp:#9b7bff;--amber:#ffb300;--red:#ff3b5c;--green:#00e676}
*{box-sizing:border-box;font-family:system-ui,-apple-system,monospace}
body{margin:0;background:var(--bg);color:var(--txt);padding:0 10px 30px}
.topbar{position:sticky;top:0;z-index:50;background:rgba(7,9,15,.95);backdrop-filter:blur(6px);border-bottom:1px solid var(--bdr);padding:10px 6px;display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:8px;margin:0 -10px 10px}
.brand{font-weight:800;color:var(--cyan);font-size:15px;letter-spacing:.5px}
.pill{padding:3px 9px;border-radius:99px;font-size:11px;font-weight:700;background:#1a2238;color:var(--cyan)}
.pill.raw{background:#3a2b08;color:var(--amber)}
.pill.cal{background:#093326;color:var(--green)}
.pill.err{background:#3d0d18;color:var(--red)}
.top-btns{display:flex;gap:6px;width:100%;max-width:340px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:10px;max-width:1280px;margin:0 auto}
.card{background:var(--card);border:1px solid var(--bdr);border-radius:12px;padding:12px}
.chdr{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px;font-size:13px;font-weight:700;color:#c9d6f0}
button{border:none;border-radius:8px;padding:9px 10px;font-weight:700;font-size:12px;cursor:pointer;color:#07090f;background:var(--cyan);transition:opacity .12s}
button:active{opacity:.75}
.btn-stop{background:var(--red);color:#fff;flex:1.2;font-size:13px;letter-spacing:.5px}
.btn-start{background:var(--green);color:#07090f;flex:1;font-size:13px}
.btn-sec{background:#1f2842;color:var(--txt)}
.btn-purp{background:var(--purp);color:#07090f}
.btn-amb{background:var(--amber);color:#07090f}
.row{display:flex;flex-wrap:wrap;gap:6px;margin-top:6px}
.row button{flex:1;min-width:64px}
/* Toggles */
.tgrid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.tbox{background:#0b0f1b;border:1px solid var(--bdr);border-radius:8px;padding:7px 8px;display:flex;justify-content:space-between;align-items:center;font-size:12px;font-weight:700}
.sw{position:relative;width:40px;height:22px}
.sw input{opacity:0;width:0;height:0}
.sl{position:absolute;inset:0;background:#26304d;border-radius:22px;transition:.18s;cursor:pointer}
.sl:before{content:"";position:absolute;height:16px;width:16px;left:3px;bottom:3px;background:#fff;border-radius:50%;transition:.18s}
.sw input:checked+.sl{background:var(--cyan)}
.sw input:checked+.sl:before{transform:translateX(18px)}
/* IR 8-channel mini line graphs */
.irgrid{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px}
@media(max-width:460px){.irgrid{grid-template-columns:repeat(2,1fr)}}
.irtile{background:#090c16;border:1px solid #1b2238;border-radius:8px;padding:5px}
.irtop{display:flex;justify-content:space-between;font-size:11px;margin-bottom:2px}
.irsub{font-size:10px;color:var(--muted);text-align:right}
canvas.irc{width:100%;height:48px;display:block}
.posbar{position:relative;height:10px;background:#182036;border-radius:99px;margin:6px 0}
.posdot{position:absolute;top:-2px;width:14px;height:14px;border-radius:50%;background:var(--cyan);transform:translateX(-50%);left:50%}
/* Compass */
.compwrap{display:flex;align-items:center;justify-content:space-around;gap:10px;flex-wrap:wrap}
#compass{width:170px;height:170px}
.bignum{font-size:26px;font-weight:800;color:var(--cyan);line-height:1.1}
.sub{font-size:11px;color:var(--muted)}
/* Motors & Sliders */
.mbar-wrap{margin:6px 0}
.mbar-bg{position:relative;height:14px;background:#161d30;border-radius:7px;overflow:hidden}
.mbar-mid{position:absolute;left:50%;top:0;bottom:0;width:2px;background:#445275}
.mbar-fill{position:absolute;top:0;bottom:0;background:var(--cyan)}
.slrow{display:grid;grid-template-columns:72px 1fr 56px;align-items:center;gap:8px;margin:7px 0;font-size:12px}
input[type=range]{width:100%;accent-color:var(--cyan)}
input[type=number]{width:100%;background:#090c16;border:1px solid var(--bdr);color:var(--txt);border-radius:6px;padding:4px;font-size:12px;text-align:center}
.statbox{background:#0a0e1a;border:1px solid var(--bdr);border-radius:8px;padding:7px 9px;font-size:11px;color:#b8c7e6;margin-top:8px;min-height:28px}
.kv{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-top:6px;text-align:center}
.kv div{background:#0a0e1a;border:1px solid var(--bdr);border-radius:8px;padding:6px 4px}
.kv b{display:block;font-size:14px;color:var(--cyan)}
</style>
</head>
<body>

<div class="topbar">
  <div>
    <span class="brand">PROJECTX PID TUNER</span>
    <span id="stPill" class="pill">IDLE</span>
    <span id="hzPill" class="pill" style="color:var(--muted)">0 Hz</span>
  </div>
  <div class="top-btns">
    <button class="btn-start" onclick="cmd('start')">START AUTO</button>
    <button class="btn-stop"  onclick="cmd('estop')">E-STOP</button>
  </div>
</div>

<div class="grid">

  <!-- 1. SUBSYSTEM POWER TOGGLES & CALIBRATION -->
  <div class="card">
    <div class="chdr">
      <span>POWER TOGGLES &amp; CALIBRATION</span>
      <button id="lineBtn" class="btn-sec" style="padding:4px 9px;font-size:11px" onclick="toggleLineMode()">WHITE LINE</button>
    </div>
    <div class="tgrid">
      <div class="tbox"><span>IR</span><label class="sw"><input id="t_ir" type="checkbox" checked onchange="sendFlags()"><span class="sl"></span></label></div>
      <div class="tbox"><span>IMU</span><label class="sw"><input id="t_imu" type="checkbox" checked onchange="sendFlags()"><span class="sl"></span></label></div>
      <div class="tbox"><span>ENC</span><label class="sw"><input id="t_enc" type="checkbox" checked onchange="sendFlags()"><span class="sl"></span></label></div>
      <div class="tbox"><span>MTR</span><label class="sw"><input id="t_mtr" type="checkbox" checked onchange="sendFlags()"><span class="sl"></span></label></div>
      <div class="tbox"><span>LED</span><label class="sw"><input id="t_led" type="checkbox" onchange="sendFlags()"><span class="sl"></span></label></div>
      <div class="tbox" style="justify-content:center;color:var(--muted);font-size:11px">GPIO 5: 1-Click</div>
    </div>

    <div class="row" style="margin-top:10px">
      <button class="btn-purp" onclick="cmd('cal_imu')">IMU Calib</button>
      <button class="btn-purp" onclick="cmd('cal_ir')">IR Auto-Sweep</button>
      <button class="btn-amb"  onclick="cmd('cal_both')">Calib Both</button>
    </div>
    <div class="row">
      <button class="btn-start" onclick="cmd('run_pid')">RUN PID TEST</button>
      <button class="btn-sec"   onclick="cmd('estop')">STOP</button>
    </div>
    <div id="statusMsg" class="statbox">Ready. Press START AUTO or GPIO 5 button.</div>
  </div>

  <!-- 2. IMU COMPASS & TURN TESTS -->
  <div class="card">
    <div class="chdr">
      <span>LSM6DSO IMU COMPASS</span>
      <span id="imuBadge" class="pill raw">RAW</span>
    </div>
    <div class="compwrap">
      <canvas id="compass" width="180" height="180"></canvas>
      <div style="text-align:center;min-width:120px">
        <div class="sub">CONTINUOUS YAW</div>
        <div id="yawVal" class="bignum">0.0&deg;</div>
        <div class="sub" style="margin-top:6px">GYRO Z RATE</div>
        <div id="gzVal" style="font-size:16px;font-weight:700;color:var(--purp)">0.0 dps</div>
        <button class="btn-sec" style="margin-top:8px;width:100%" onclick="cmd('zero_yaw')">Zero Yaw</button>
      </div>
    </div>
    <div class="row" style="margin-top:10px">
      <button onclick="cmd('turn',-90)">-90&deg; Left</button>
      <button onclick="cmd('turn',90)">+90&deg; Right</button>
      <button class="btn-amb" onclick="cmd('turn',180)">180&deg; Turn</button>
    </div>
    <div id="lastTestMsg" class="statbox">Last Turn / Distance Test: --</div>
  </div>

  <!-- 3. 8-CH IR ARRAY INDIVIDUAL LINE GRAPHS -->
  <div class="card" style="grid-column:1/-1">
    <div class="chdr">
      <span>POLOLU QTRX-8RC (LIVE WAVEFORMS)</span>
      <div>
        <span style="font-size:12px;margin-right:8px">Pos: <b id="irPos" style="color:var(--cyan)">3500</b> | Err: <b id="irErr" style="color:var(--purp)">0</b></span>
        <span id="irBadge" class="pill raw">RAW</span>
      </div>
    </div>
    <div class="posbar"><div id="posDot" class="posdot"></div></div>
    <div id="irGrid" class="irgrid"></div>
  </div>

  <!-- 4. PID SLIDERS, LIVE MOTOR PWM & SPEED -->
  <div class="card">
    <div class="chdr">
      <span>PID TUNING &amp; LIVE MOTOR OUTPUT</span>
      <span id="pidTerms" class="sub">P:0 I:0 D:0</span>
    </div>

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

    <canvas id="errChart" height="55" style="width:100%;height:55px;background:#090c16;border:1px solid var(--bdr);border-radius:8px;margin:6px 0"></canvas>

    <div class="slrow"><span>Base PWM</span><input id="s_base" type="range" min="40" max="240" step="1" oninput="syncP('base',this.value)"><input id="n_base" type="number" min="40" max="240" onchange="syncP('base',this.value)"></div>
    <div class="slrow"><span>Max PWM</span><input id="s_max"  type="range" min="80" max="255" step="1" oninput="syncP('max',this.value)"><input id="n_max"  type="number" min="80" max="255" onchange="syncP('max',this.value)"></div>
    <div class="slrow"><span>Kp</span><input id="s_kp" type="range" min="0" max="0.15" step="0.001" oninput="syncP('kp',this.value)"><input id="n_kp" type="number" step="0.001" onchange="syncP('kp',this.value)"></div>
    <div class="slrow"><span>Ki</span><input id="s_ki" type="range" min="0" max="0.05" step="0.0005" oninput="syncP('ki',this.value)"><input id="n_ki" type="number" step="0.0005" onchange="syncP('ki',this.value)"></div>
    <div class="slrow"><span>Kd</span><input id="s_kd" type="range" min="0" max="1.2" step="0.005" oninput="syncP('kd',this.value)"><input id="n_kd" type="number" step="0.005" onchange="syncP('kd',this.value)"></div>

    <div class="row">
      <button class="btn-start" onclick="cmd('save_nvs')">Save Flash (NVS)</button>
      <button class="btn-sec"   onclick="cmd('reset_nvs')">Reset Defaults</button>
    </div>
  </div>

  <!-- 5. ENCODER DIAGNOSTICS & DISTANCE TESTS -->
  <div class="card">
    <div class="chdr">
      <span>ENCODERS &amp; DISTANCE ACCURACY</span>
      <button class="btn-sec" style="padding:4px 9px;font-size:11px" onclick="cmd('zero_enc')">Zero Both</button>
    </div>

    <div class="kv">
      <div><span class="sub">LEFT (mm)</span><b id="distL">0.0</b><span id="tkL" class="sub">0 tk</span></div>
      <div><span class="sub">RIGHT (mm)</span><b id="distR">0.0</b><span id="tkR" class="sub">0 tk</span></div>
      <div><span class="sub">AVG / DIFF</span><b id="distAvg">0.0</b><span id="distDiff" class="sub">Diff: 0.0</span></div>
    </div>

    <div class="sub" style="margin-top:10px">PRESET DISTANCE TESTS (Measure w/ Ruler)</div>
    <div class="row">
      <button onclick="cmd('dist',10)">10 mm</button>
      <button onclick="cmd('dist',15)">15 mm</button>
      <button onclick="cmd('dist',20)">20 mm</button>
      <button onclick="cmd('dist',30)">30 mm</button>
    </div>
    <div class="row">
      <button class="btn-purp" onclick="cmd('dist',35)">35 mm (Axle)</button>
      <button class="btn-purp" onclick="cmd('dist',50)">50 mm (End)</button>
      <button class="btn-amb"  onclick="cmd('dist',100)">100 mm</button>
    </div>
    <div class="row" style="align-items:center">
      <input id="customDist" type="number" value="200" style="flex:1;padding:8px" placeholder="Custom mm">
      <button class="btn-sec" onclick="cmd('dist', parseFloat(document.getElementById('customDist').value)||0)">Go Custom mm</button>
    </div>
  </div>

</div>

<script>
const PINS = [23,19,18,17,16,13,4,15];
const STATES = ['IDLE','CALIB_IMU','CALIB_IR','PID_RUN','TURN_TEST','DIST_TEST','E-STOP'];
const HIST_LEN = 40;
const irHist = Array.from({length:8}, () => Array(HIST_LEN).fill(0));
const errHist = Array(60).fill(0);
let paramsLoaded = false;
let lineMode = 0;
let pTimer = null;

// Build 8 individual IR line graph tiles
const irGrid = document.getElementById('irGrid');
PINS.forEach((p, i) => {
  irGrid.innerHTML += `<div class="irtile">
    <div class="irtop"><span>S${i} (P${p})</span><b id="irv${i}" style="color:var(--cyan)">0</b></div>
    <canvas class="irc" id="irc${i}" width="140" height="48"></canvas>
    <div class="irsub" id="irm${i}">min:0 max:2500</div>
  </div>`;
});

function cmd(c, v=0) {
  fetch(`/api/cmd?c=${c}&v=${v}`).catch(()=>{});
  if (c === 'reset_nvs') paramsLoaded = false;
}

function sendFlags() {
  const q = `ir=${t_ir.checked?1:0}&imu=${t_imu.checked?1:0}&enc=${t_enc.checked?1:0}&mtr=${t_mtr.checked?1:0}&led=${t_led.checked?1:0}`;
  fetch('/api/flags?' + q).catch(()=>{});
}

function toggleLineMode() {
  lineMode = lineMode ? 0 : 1;
  pushParams();
}

function syncP(k, val) {
  document.getElementById('s_'+k).value = val;
  document.getElementById('n_'+k).value = val;
  clearTimeout(pTimer);
  pTimer = setTimeout(pushParams, 60);
}

function pushParams() {
  const q = `kp=${n_kp.value}&ki=${n_ki.value}&kd=${n_kd.value}&base=${n_base.value}&max=${n_max.value}&lm=${lineMode}`;
  fetch('/api/params?' + q).catch(()=>{});
}

function drawCompass(yaw) {
  const c = document.getElementById('compass');
  const ctx = c.getContext('2d');
  const cx = 90, cy = 90, r = 74;
  ctx.clearRect(0, 0, 180, 180);

  // Outer dial
  ctx.strokeStyle = '#253152'; ctx.lineWidth = 3;
  ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI*2); ctx.stroke();

  // Tick marks every 15 deg
  for (let a = 0; a < 360; a += 15) {
    const rad = (a - 90) * Math.PI / 180;
    const len = (a % 90 === 0) ? 10 : (a % 45 === 0 ? 7 : 4);
    ctx.strokeStyle = (a % 90 === 0) ? '#00e5ff' : '#3a486e';
    ctx.lineWidth = (a % 90 === 0) ? 2 : 1;
    ctx.beginPath();
    ctx.moveTo(cx + (r - len)*Math.cos(rad), cy + (r - len)*Math.sin(rad));
    ctx.lineTo(cx + r*Math.cos(rad), cy + r*Math.sin(rad));
    ctx.stroke();
  }

  // Labels: 0 top, +90 right, -90 left, +-180 bottom
  ctx.fillStyle = '#c9d6f0'; ctx.font = 'bold 11px monospace'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText('0°', cx, cy - r + 19);
  ctx.fillText('+90°', cx + r - 22, cy);
  ctx.fillText('-90°', cx - r + 22, cy);
  ctx.fillText('±180°', cx, cy + r - 19);

  // Needle (+yaw rotates clockwise toward +90 right)
  const nRad = (yaw - 90) * Math.PI / 180;
  ctx.strokeStyle = '#ff3b5c'; ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(cx - 16*Math.cos(nRad), cy - 16*Math.sin(nRad));
  ctx.lineTo(cx + (r - 22)*Math.cos(nRad), cy + (r - 22)*Math.sin(nRad));
  ctx.stroke();

  // Tip dot & center pivot
  ctx.fillStyle = '#00e5ff';
  ctx.beginPath(); ctx.arc(cx + (r - 22)*Math.cos(nRad), cy + (r - 22)*Math.sin(nRad), 4, 0, Math.PI*2); ctx.fill();
  ctx.fillStyle = '#fff';
  ctx.beginPath(); ctx.arc(cx, cy, 4, 0, Math.PI*2); ctx.fill();
}

function drawSpark(id, arr, maxY, color, midZero=false) {
  const c = document.getElementById(id);
  const ctx = c.getContext('2d');
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);

  ctx.strokeStyle = '#1d253d'; ctx.lineWidth = 1;
  ctx.beginPath();
  const gy = midZero ? h/2 : h*0.5;
  ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke();

  ctx.strokeStyle = color; ctx.lineWidth = 1.8;
  ctx.beginPath();
  for (let i = 0; i < arr.length; i++) {
    const x = (i / (arr.length - 1)) * w;
    let norm = midZero ? (0.5 - (arr[i] / (2 * maxY))) : (1 - (arr[i] / maxY));
    norm = Math.max(0.05, Math.min(0.95, norm));
    const y = norm * h;
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

function setMotorBar(id, pwm) {
  const el = document.getElementById(id);
  const pct = Math.min(50, Math.abs(pwm) * 50 / 255);
  if (pwm >= 0) {
    el.style.left = '50%'; el.style.width = pct + '%'; el.style.background = '#00e5ff';
  } else {
    el.style.left = (50 - pct) + '%'; el.style.width = pct + '%'; el.style.background = '#ff3b5c';
  }
}

function poll() {
  fetch('/api/state').then(r => r.json()).then(d => {
    // Top bar
    const sp = document.getElementById('stPill');
    sp.textContent = STATES[d.st] || 'IDLE';
    sp.className = 'pill ' + (d.st === 6 ? 'err' : (d.st === 3 ? 'cal' : ''));
    document.getElementById('hzPill').textContent = d.hz + ' Hz';
    document.getElementById('statusMsg').textContent = d.msg;
    document.getElementById('lastTestMsg').textContent = d.tmsg || 'Last Turn / Distance Test: --';

    // Badges (RAW vs CALIBRATED)
    const irB = document.getElementById('irBadge');
    irB.textContent = d.irc ? 'CALIBRATED' : 'RAW';
    irB.className = 'pill ' + (d.irc ? 'cal' : 'raw');

    const imuB = document.getElementById('imuBadge');
    imuB.textContent = !d.imuf ? 'NOT FOUND' : (d.imuc ? 'CALIBRATED' : 'RAW');
    imuB.className = 'pill ' + (!d.imuf ? 'err' : (d.imuc ? 'cal' : 'raw'));

    // Toggles sync
    t_ir.checked = !!d.fl[0]; t_imu.checked = !!d.fl[1]; t_enc.checked = !!d.fl[2];
    t_mtr.checked = !!d.fl[3]; t_led.checked = !!d.fl[4];
    lineMode = d.p.lm;
    document.getElementById('lineBtn').textContent = lineMode ? 'BLACK LINE' : 'WHITE LINE';

    // Load PID sliders once on page open / reset
    if (!paramsLoaded) {
      paramsLoaded = true;
      s_base.value = n_base.value = d.p.base;
      s_max.value  = n_max.value  = d.p.max;
      s_kp.value   = n_kp.value   = d.p.kp;
      s_ki.value   = n_ki.value   = d.p.ki;
      s_kd.value   = n_kd.value   = d.p.kd;
    }

    // IR graphs + values
    document.getElementById('irPos').textContent = d.pos;
    document.getElementById('irErr').textContent = (d.err >= 0 ? '+' : '') + d.err;
    document.getElementById('posDot').style.left = (d.pos * 100 / 7000) + '%';
    const irMaxY = d.irc ? 1000 : 2500;
    const irCol = d.irc ? '#00e5ff' : '#ffb300';
    for (let i = 0; i < 8; i++) {
      irHist[i].push(d.ir[i]); irHist[i].shift();
      document.getElementById('irv'+i).textContent = d.ir[i];
      document.getElementById('irm'+i).textContent = `${d.imn[i]} / ${d.imx[i]}`;
      drawSpark('irc'+i, irHist[i], irMaxY, irCol, false);
    }

    // IMU compass
    document.getElementById('yawVal').textContent = (d.yaw >= 0 ? '+' : '') + d.yaw.toFixed(1) + '°';
    document.getElementById('gzVal').textContent  = (d.gz >= 0 ? '+' : '') + d.gz.toFixed(1) + ' dps';
    drawCompass(d.yaw);

    // Motors + Speed + PID error chart
    document.getElementById('velMM').textContent = d.vavg.toFixed(1);
    document.getElementById('velCM').textContent = (d.vavg / 10).toFixed(1);
    document.getElementById('pwmTxt').textContent = `${d.pwml} / ${d.pwmr}`;
    document.getElementById('pwmL').textContent = d.pwml;
    document.getElementById('pwmR').textContent = d.pwmr;
    setMotorBar('barL', d.pwml); setMotorBar('barR', d.pwmr);
    document.getElementById('pidTerms').textContent = `P:${d.pt.toFixed(1)}  I:${d.it.toFixed(1)}  D:${d.dt.toFixed(1)}`;

    errHist.push(d.err); errHist.shift();
    drawSpark('errChart', errHist, 3500, '#9b7bff', true);

    // Encoders
    document.getElementById('distL').textContent = d.dl.toFixed(1);
    document.getElementById('distR').textContent = d.dr.toFixed(1);
    document.getElementById('distAvg').textContent = d.da.toFixed(1);
    document.getElementById('tkL').textContent = d.el + ' tk';
    document.getElementById('tkR').textContent = d.er + ' tk';
    const diff = d.dl - d.dr;
    document.getElementById('distDiff').textContent = 'Diff: ' + (diff >= 0 ? '+' : '') + diff.toFixed(1);
  }).catch(()=>{});
}

drawCompass(0);
setInterval(poll, 120);
poll();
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
    snprintf(_jsonBuf, sizeof(_jsonBuf),
        "{\"st\":%u,\"hz\":%u,\"irc\":%d,\"imuc\":%d,\"imuf\":%d,"
        "\"ir\":[%u,%u,%u,%u,%u,%u,%u,%u],"
        "\"imn\":[%u,%u,%u,%u,%u,%u,%u,%u],"
        "\"imx\":[%u,%u,%u,%u,%u,%u,%u,%u],"
        "\"pos\":%u,\"err\":%d,\"yaw\":%.2f,\"gz\":%.2f,"
        "\"el\":%ld,\"er\":%ld,\"dl\":%.2f,\"dr\":%.2f,\"da\":%.2f,\"vavg\":%.1f,"
        "\"pwml\":%d,\"pwmr\":%d,\"pt\":%.2f,\"it\":%.2f,\"dt\":%.2f,"
        "\"fl\":[%d,%d,%d,%d,%d],"
        "\"p\":{\"kp\":%.4f,\"ki\":%.5f,\"kd\":%.4f,\"base\":%d,\"max\":%d,\"lm\":%u},"
        "\"msg\":\"%s\",\"tmsg\":\"%s\"}",
        t.state, t.loopHz, t.irCalibrated ? 1 : 0, t.imuCalibrated ? 1 : 0, t.imuFound ? 1 : 0,
        t.irVal[0], t.irVal[1], t.irVal[2], t.irVal[3], t.irVal[4], t.irVal[5], t.irVal[6], t.irVal[7],
        t.irMin[0], t.irMin[1], t.irMin[2], t.irMin[3], t.irMin[4], t.irMin[5], t.irMin[6], t.irMin[7],
        t.irMax[0], t.irMax[1], t.irMax[2], t.irMax[3], t.irMax[4], t.irMax[5], t.irMax[6], t.irMax[7],
        t.irPos, t.irErr, t.yawDeg, t.gyroZ,
        (long)t.encL, (long)t.encR, t.distL, t.distR, t.distAvg, t.velAvg,
        t.pwmL, t.pwmR, t.pTerm, t.iTerm, t.dTerm,
        t.flags.irOn?1:0, t.flags.imuOn?1:0, t.flags.encOn?1:0, t.flags.motorOn?1:0, t.flags.ledOn?1:0,
        t.params.kp, t.params.ki, t.params.kd, t.params.basePwm, t.params.maxPwm, t.params.lineMode,
        t.statusMsg, t.lastTestMsg
    );
    _dashServer.send(200, "application/json", _jsonBuf);
}

static void handleCmd() {
    String c = _dashServer.arg("c");
    float  v = _dashServer.hasArg("v") ? _dashServer.arg("v").toFloat() : 0.0f;
    BotCommand cmd = {};
    cmd.value = v;

    if      (c == "start")     cmd.type = CMD_START_AUTO;
    else if (c == "run_pid")   cmd.type = CMD_RUN_PID;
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
    _dashServer.on("/api/cmd",    handleCmd);
    _dashServer.on("/api/flags",  handleFlags);
    _dashServer.on("/api/params", handleParams);
    _dashServer.begin();

    // Pin WebServer to Core 0 so Core 1 250Hz control loop has zero jitter
    xTaskCreatePinnedToCore(dashboardTask, "DashTask", 8192, nullptr, 1, nullptr, 0);

    Serial.printf("Dashboard ON -> http://%s (SSID: %s | PASS: %s)\n",
                  WiFi.softAPIP().toString().c_str(), WIFI_AP_SSID, WIFI_AP_PASS);
}
#endif