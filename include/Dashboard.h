#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "Config.h"
#include "IRSensor.h"
#include "Encoders.h"
#include "IMU.h"
#include "Motors.h"

namespace Dashboard {
    WebServer server(80);

    bool isArmed = false;
    int steerSign = 1;
    float Kp = DEFAULT_KP;
    float Ki = DEFAULT_KI;
    float Kd = DEFAULT_KD;
    int basePwm = DEFAULT_BASE_PWM;

    float liveErr = 0.0f;
    float liveSteer = 0.0f;
    int activeIR = 0;
    String lastLog = "System Ready";

    const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ProjectX Cockpit</title>
<style>
  :root{--bg:#07090F;--card:#0E1320;--bdr:#1C253B;--cy:#00E5FF;--vi:#9B7BFF;--rd:#FF3B5C;--gn:#00E676;--tx:#E6EDF7;--mt:#7B8AB0}
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:var(--bg);color:var(--tx);font-family:system-ui,sans-serif;padding:12px}
  header{display:flex;justify-content:space-between;align-items:center;background:var(--card);border:1px solid var(--bdr);border-radius:10px;padding:12px 16px;margin-bottom:12px}
  h1{font-size:1.1rem} h1 span{color:var(--cy)}
  .badge{font-family:monospace;font-size:.8rem;padding:4px 10px;border-radius:99px;background:#131B2E;border:1px solid var(--bdr)}
  .grid{display:grid;grid-template-columns:330px 1fr;gap:12px}
  @media(max-width:820px){.grid{grid-template-columns:1fr}}
  .card{background:var(--card);border:1px solid var(--bdr);border-radius:10px;padding:14px;margin-bottom:12px}
  h2{font-size:.78rem;text-transform:uppercase;letter-spacing:1px;color:var(--mt);margin-bottom:10px}
  .btns{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:12px}
  button{font-weight:700;font-size:.82rem;padding:10px;border-radius:8px;border:1px solid var(--bdr);background:#131A2B;color:var(--tx);cursor:pointer}
  button:hover{border-color:var(--cy)}
  .stop{grid-column:span 2;background:rgba(255,59,92,.18);border-color:var(--rd);color:var(--rd);font-size:.95rem}
  .start{background:rgba(0,230,118,.15);border-color:var(--gn);color:var(--gn)}
  .acc{border-color:var(--vi);color:var(--vi)}
  .row{margin-bottom:11px}
  .rhead{display:flex;justify-content:space-between;font-family:monospace;font-size:.8rem;margin-bottom:4px}
  .rhead span:last-child{color:var(--cy);font-weight:700}
  input[type=range]{width:100%;accent-color:var(--cy)}
  .ir-wrap{display:grid;grid-template-columns:repeat(8,1fr);gap:6px;margin-bottom:10px}
  @media(max-width:1100px){.ir-wrap{grid-template-columns:repeat(4,1fr)}}
  .ir-cell{background:#080B14;border:1px solid var(--bdr);border-radius:7px;padding:5px 6px}
  .ir-head{display:flex;justify-content:space-between;font-family:monospace;font-size:.7rem;margin-bottom:3px;color:var(--mt)}
  .ir-head b{color:var(--cy)}
  .stats{display:grid;grid-template-columns:repeat(5,1fr);gap:8px;margin-bottom:10px}
  @media(max-width:700px){.stats{grid-template-columns:repeat(2,1fr)}}
  .stat{background:#080B14;border:1px solid var(--bdr);border-radius:8px;padding:8px;font-family:monospace}
  .stat small{display:block;color:var(--mt);font-size:.68rem}
  .stat b{font-size:.95rem;color:var(--cy)}
  .charts{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  canvas{width:100%;height:125px;background:#080B14;border:1px solid var(--bdr);border-radius:8px;display:block}
  canvas.ir-cv{height:42px;border:none;border-radius:4px;background:#06080E}
  .log{font-family:monospace;font-size:.78rem;color:#A9B7D0;background:#06080E;border:1px solid var(--bdr);padding:8px;border-radius:8px;margin-top:10px}
</style>
</head>
<body>
<header>
  <h1>PROJECT<span>X</span> // LIVE COCKPIT</h1>
  <div class="badge" id="st">CONNECTING...</div>
</header>

<div class="grid">
  <div>
    <div class="card">
      <h2>Controls & Calibration</h2>
      <div class="btns">
        <button class="stop" onclick="cmd('stop')">EMERGENCY STOP</button>
        <button class="start" onclick="cmd('start')">START / ARM</button>
        <button class="acc" onclick="cmd('cal')">CAL IR (4s)</button>
        <button class="acc" onclick="cmd('cim')">CAL IMU</button>
        <button onclick="cmd('invert')">INVERT STEER</button>
        <button onclick="cmd('reset_enc')">RESET TICKS</button>
        <button onclick="cmd('test_motor')">PULSE MOTORS</button>
      </div>

      <h2>PID & Speed</h2>
      <div class="row"><div class="rhead"><span>Kp</span><span id="v_kp">0.0250</span></div>
        <input type="range" id="s_kp" min="0" max="0.25" step="0.001" value="0.025" oninput="setP('kp',this.value)"></div>
      <div class="row"><div class="rhead"><span>Ki</span><span id="v_ki">0.0000</span></div>
        <input type="range" id="s_ki" min="0" max="0.05" step="0.0005" value="0" oninput="setP('ki',this.value)"></div>
      <div class="row"><div class="rhead"><span>Kd</span><span id="v_kd">0.1800</span></div>
        <input type="range" id="s_kd" min="0" max="1.2" step="0.005" value="0.18" oninput="setP('kd',this.value)"></div>
      <div class="row"><div class="rhead"><span>Base PWM</span><span id="v_base">115</span></div>
        <input type="range" id="s_base" min="0" max="255" step="1" value="115" oninput="setP('base',this.value)"></div>
    </div>
  </div>

  <div>
    <div class="card">
      <h2>ARC-16 Sensor Array (CH15 Left &rarr; CH0 Right)</h2>
      <div class="ir-wrap" id="irBox"></div>

      <div class="stats">
        <div class="stat"><small>IR AVG</small><b id="m_iravg">0.0</b></div>
        <div class="stat"><small>IMU YAW</small><b id="m_yaw">0.0°</b></div>
        <div class="stat"><small>GYRO Z</small><b id="m_gz">0.0 dps</b></div>
        <div class="stat"><small>TICKS L / R</small><b id="m_tk">0 / 0</b></div>
        <div class="stat"><small>DISTANCE</small><b id="m_dist">0 mm</b></div>
      </div>

      <div class="charts">
        <div><div class="rhead"><span>Line Error</span><span id="c_err">0</span></div><canvas id="gErr" width="380" height="125"></canvas></div>
        <div><div class="rhead"><span>Steer Output</span><span id="c_str">0</span></div><canvas id="gStr" width="380" height="125"></canvas></div>
        <div><div class="rhead"><span>Left PWM</span><span id="c_pL">0</span></div><canvas id="gPL" width="380" height="125"></canvas></div>
        <div><div class="rhead"><span>Right PWM</span><span id="c_pR">0</span></div><canvas id="gPR" width="380" height="125"></canvas></div>
      </div>

      <div class="log" id="logBox">Ready.</div>
    </div>
  </div>
</div>

<script>
const irCvs=[], irVals=[], irHist=[], IR_MAX=50, irBox=document.getElementById('irBox');
for(let i=0;i<16;i++){
  const ch=15-i;
  const cell=document.createElement('div');
  cell.className='ir-cell';
  cell.innerHTML=`<div class="ir-head"><span>CH${ch}</span><b id="irv_${i}">0</b></div><canvas class="ir-cv" width="110" height="42"></canvas>`;
  irBox.appendChild(cell);
  irVals.push(cell.querySelector('b'));
  irCvs.push(cell.querySelector('canvas'));
  irHist.push([]);
}
function drawIR(i,v){
  const arr=irHist[i];
  arr.push(v);
  if(arr.length>IR_MAX)arr.shift();
  irVals[i].textContent=v;
  irVals[i].style.color=(v>=500)?'#00E676':'#00E5FF';
  const c=irCvs[i],x=c.getContext('2d');
  x.clearRect(0,0,c.width,c.height);
  x.strokeStyle='#1C253B';x.lineWidth=1;
  x.beginPath();x.moveTo(0,c.height/2);x.lineTo(c.width,c.height/2);x.stroke();
  if(arr.length<2)return;
  x.strokeStyle=(v>=500)?'#00E676':'#00E5FF';x.lineWidth=1.6;x.beginPath();
  arr.forEach((pt,k)=>{
    const px=(k/(IR_MAX-1))*c.width;
    const py=c.height-2-(Math.max(0,Math.min(1000,pt))/1000)*(c.height-4);
    k?x.lineTo(px,py):x.moveTo(px,py);
  });
  x.stroke();
}
const hist={err:[],str:[],pL:[],pR:[]}, MAX=90;
function push(k,v){hist[k].push(v);if(hist[k].length>MAX)hist[k].shift();document.getElementById('c_'+k).textContent=v.toFixed(1);}
function draw(id,arr,mn,mx,col){
  const c=document.getElementById(id),x=c.getContext('2d');
  x.clearRect(0,0,c.width,c.height);
  x.strokeStyle='#1C253B';x.beginPath();x.moveTo(0,c.height/2);x.lineTo(c.width,c.height/2);x.stroke();
  if(arr.length<2)return;
  x.strokeStyle=col;x.lineWidth=2;x.beginPath();
  arr.forEach((v,i)=>{
    const px=(i/(MAX-1))*c.width;
    const py=c.height-((Math.max(mn,Math.min(mx,v))-mn)/(mx-mn))*c.height;
    i?x.lineTo(px,py):x.moveTo(px,py);
  });
  x.stroke();
}
function cmd(c){fetch('/cmd?c='+encodeURIComponent(c));}
let tmr={};
function setP(p,v){
  document.getElementById('v_'+p).textContent=(p==='base')?parseInt(v):parseFloat(v).toFixed(4);
  clearTimeout(tmr[p]);
  tmr[p]=setTimeout(()=>cmd('set_'+p+':'+v),40);
}
async function poll(){
  try{
    const r=await fetch('/data');
    const d=await r.json();
    const st=document.getElementById('st');
    st.textContent=d.arm?'ARMED // LIVE':'DISARMED // LIVE';
    st.style.color=d.arm?'#00E676':'#00E5FF';
    d.ir.forEach((v,i)=>drawIR(i,v));
    const irAvg=d.ir.length?d.ir.reduce((a,b)=>a+b,0)/d.ir.length:0;
    const avgEl=document.getElementById('m_iravg');
    avgEl.textContent=irAvg.toFixed(1);
    avgEl.style.color=(irAvg>=500)?'#00E676':'#00E5FF';
    document.getElementById('m_yaw').textContent=d.yaw.toFixed(1)+'°';
    document.getElementById('m_gz').textContent=d.gz.toFixed(1)+' dps';
    document.getElementById('m_tk').textContent=d.tL+' / '+d.tR;
    document.getElementById('m_dist').textContent=d.dist.toFixed(0)+' mm';
    document.getElementById('logBox').textContent=d.log;
    push('err',d.err);push('str',d.str);push('pL',d.pL);push('pR',d.pR);
    draw('gErr',hist.err,-7500,7500,'#00E5FF');
    draw('gStr',hist.str,-255,255,'#9B7BFF');
    draw('gPL',hist.pL,-255,255,'#00E676');
    draw('gPR',hist.pR,-255,255,'#FFAB00');
  }catch(e){
    const st=document.getElementById('st');
    st.textContent='OFFLINE';st.style.color='#FF3B5C';
  }
}
setInterval(poll,60);
</script>
</body>
</html>
)rawliteral";

    inline void handleData() {
        char json[560];
        int n = snprintf(json, sizeof(json),
            "{\"arm\":%d,\"err\":%.1f,\"str\":%.1f,\"pL\":%d,\"pR\":%d,"
            "\"yaw\":%.1f,\"gz\":%.1f,\"tL\":%ld,\"tR\":%ld,\"dist\":%.1f,"
            "\"log\":\"%s\",\"ir\":[",
            isArmed ? 1 : 0, liveErr, liveSteer, Motors::pwmL, Motors::pwmR,
            IMU::yawDeg, IMU::rateZ, Encoders::ticksL, Encoders::ticksR, Encoders::getDistanceMm(),
            lastLog.c_str());

        // Print CH15 (Leftmost) to CH0 (Rightmost)
        for (int i = 15; i >= 0; i--) {
            n += snprintf(json + n, sizeof(json) - n, "%d%s", IRSensor::norm[i], (i > 0) ? "," : "]}");
        }
        server.send(200, "application/json", json);
    }

    inline void handleCmd() {
        String c = server.arg("c");
        if (c == "start") {
            isArmed = true;
            digitalWrite(PIN_LED3, HIGH);
            lastLog = "System ARMED";
        } else if (c == "stop") {
            isArmed = false;
            Motors::stop();
            digitalWrite(PIN_LED3, LOW);
            lastLog = "EMERGENCY STOP";
        } else if (c == "cal") {
            isArmed = false;
            Motors::stop();
            server.send(200, "text/plain", "OK");
            IRSensor::calibrate(4000);
            lastLog = "IR Calibrated (CH7 Black=" + String(IRSensor::calMin[7]) + ", White=" + String(IRSensor::calMax[7]) + ")";
            return;
        } else if (c == "cim") {
            isArmed = false;
            Motors::stop();
            IMU::calibrate(250);
            lastLog = IMU::ready ? "IMU Calibrated (Yaw = 0)" : "IMU Not Detected on I2C";
        } else if (c == "invert") {
            steerSign = -steerSign;
            lastLog = (steerSign > 0) ? "Steer: NORMAL (+1)" : "Steer: INVERTED (-1)";
        } else if (c == "reset_enc") {
            Encoders::reset();
            lastLog = "Encoder Ticks Reset";
        } else if (c == "test_motor") {
            isArmed = false;
            server.send(200, "text/plain", "OK");
            Motors::setSpeeds(100, 100);
            delay(300);
            Motors::stop();
            lastLog = "Motor Pulse Test Done (Check Ticks!)";
            return;
        } else if (c.startsWith("set_kp:")) {
            Kp = c.substring(7).toFloat();
            lastLog = "Kp = " + String(Kp, 4);
        } else if (c.startsWith("set_ki:")) {
            Ki = c.substring(7).toFloat();
            lastLog = "Ki = " + String(Ki, 4);
        } else if (c.startsWith("set_kd:")) {
            Kd = c.substring(7).toFloat();
            lastLog = "Kd = " + String(Kd, 4);
        } else if (c.startsWith("set_base:")) {
            basePwm = constrain(c.substring(9).toInt(), 0, 255);
            lastLog = "Base PWM = " + String(basePwm);
        }
        server.send(200, "text/plain", "OK");
    }

    inline void init() {
        WiFi.mode(WIFI_AP);
        WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);

        server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
        server.on("/data", handleData);
        server.on("/cmd", handleCmd);
        server.begin();
    }

    inline void update() {
        server.handleClient();
    }
}