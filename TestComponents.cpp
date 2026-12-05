//
// ProjectX Component Testing Dashboard
// Simple web-based UI for testing all ESP32 components
// Reference: Config.h pins, existing main.cpp logic
//

#pragma once

#include <Arduino.h>
#include "Config.h"

// ==================== GLOBAL STATE ====================

// Run mode: TEST or COMPETITION
enum RunMode { MODE_TEST, MODE_COMPETITION };
RunMode activeMode = MODE_TEST;

// ==================== SENSOR STATE ====================

// IR Array values
int calMin[16];
int calMax[16];
int normValues[16];
unsigned long calStartTime = 0;
bool isCalibratingIR = false;

// Encoder state
volatile long ticksL = 0;
volatile long ticksR = 0;
volatile uint8_t prevStateL = 0;
volatile uint8_t prevStateR = 0;

// IMU state
float gyroZBias = 0.0f;
float liveRateZ = 0.0f;
float totalYawDeg = 0.0f;
float turnYawDeg = 0.0f;
unsigned long lastUs = 0;

// Motor state
int trimL = 0;
int trimR = 0;
int lastPwmL = 0;
int lastPwmR = 0;

// PID gains (tunable via web UI)
float Kp = DEFAULT_KP;
float Ki = DEFAULT_KI;
float Kd = DEFAULT_KD;

// Base PWM (motor speed slider)
int basePwm = EXPLORE_BASE_PWM;

// ==================== FLAGS ====================

bool isArmed = false;
bool emergencyStop = false;

// Calibration timing
unsigned long calTimerStart = 0;
const unsigned long CAL_DURATION_MS = 10000; // 10 seconds

// ==================== FUNCTION PROTOTYPES ====================

// Sensor functions
void initIRSensors();
void calibrateIRSweep();
ZoneSignature readZonesIMU();

// Encoder functions (using QEM table)
void updateEncoders();
long getAverageTicks();
float getDistanceMm();

// IMU functions
void initIMU();
void calibrateIMU();
void updateIMU();

// Motor functions
void setMotorSpeeds(int left, int right);
void stopMotors();

// Web server state (will be defined in .ino or main)
extern const char* ssid;
extern const char* password;

// ==================== IR SENSOR INITIALIZATION ====================

void initIRSensors() {
    analogReadResolution(10);
    analogSetPinAttenuation(PIN_ARC16_SIG, ADC_11db);

    for (int i = 0; i < 16; i++) {
        calMin[i] = 100;
        calMax[i] = 900;
    }

    // Setup multiplexer pins
    pinMode(PIN_MUX_S0, OUTPUT);
    pinMode(PIN_MUX_S1, OUTPUT);
    pinMode(PIN_MUX_S2, OUTPUT);
    pinMode(PIN_MUX_S3, OUTPUT);
    pinMode(PIN_MUX_EN_DUMMY, OUTPUT);
    digitalWrite(PIN_MUX_EN_DUMMY, LOW); // EN tied to GND
}

// ==================== IR CALIBRATION ====================

void calibrateIRSweep() {
    // Set all cal mins to max
    for (int i = 0; i < 16; i++) {
        calMin[i] = 1023;
        calMax[i] = 0;
    }

    calStartTime = millis();
    isCalibratingIR = true;

    while (isCalibratingIR) {
        unsigned long now = millis();
        // Blink LED during calibration
        digitalWrite(PIN_LED3, (now / 100) % 2);

        // Read all 16 channels via mux
        sensors.read(rawValues); // Need ARC16 library

        for (int i = 0; i < 16; i++) {
            if (rawValues[i] < calMin[i]) calMin[i] = rawValues[i];
            if (rawValues[i] > calMax[i]) calMax[i] = rawValues[i];
        }

        // Stop after 10 seconds
        if (now - calStartTime >= CAL_DURATION_MS) {
            isCalibratingIR = false;
            digitalWrite(PIN_LED3, LOW);
        }
        delay(4);
    }
}

// ==================== ZONE READING (with IMU) ====================

ZoneSignature readZonesIMU() {
    sensors.read(rawValues);

    long weightedSum = 0;
    long totalSignal = 0;
    int active = 0;

    for (int i = 0; i < 16; i++) {
        int span = calMax[i] - calMin[i];
        int val = 0;
        if (span > 50) {
            val = map(constrain(rawValues[i], calMin[i], calMax[i]), calMin[i], calMax[i], 0, 1000);
            if (DEFAULT_LINE_MODE == TRACK_LINE_WHITE) val = 1000 - val;
        }
        if (val < 150) val = 0;
        normValues[i] = val;

        if (val > 600) active++;
        weightedSum += (long)i * 1000L * val;
        totalSignal += val;
    }

    ZoneSignature z;
    z.activeCount = active;

    int lCount = (normValues[0] > 600) + (normValues[1] > 600) + (normValues[2] > 600);
    int cCount = (normValues[6] > 600) + (normValues[7] > 600) + (normValues[8] > 600) + (normValues[9] > 600);
    int rCount = (normValues[13] > 600) + (normValues[14] > 600) + (normValues[15] > 600);

    z.leftWing  = (lCount >= 2);
    z.center    = (cCount >= 1);
    z.rightWing = (rCount >= 2);

    if (totalSignal < 300) {
        z.lineErr = (lastValidErr >= 0) ? 7500.0f : -7500.0f;
    } else {
        float pos = (float)weightedSum / (float)totalSignal;
        z.lineErr = pos - 7500.0f;
        lastValidErr = z.lineErr;
    }
    return z;
}

// ==================== ENCODER FUNCTIONS (QEM TABLE) ====================

void updateEncoders() {
    // Left encoder ISR
    uint8_t currL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
    ticksL = ticksL + QEM_TABLE[(prevStateL << 2) | currL];
    prevStateL = currL;

    // Right encoder ISR
    uint8_t currR = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
    ticksR = ticksR + QEM_TABLE[(prevStateR << 2) | currR];
    prevStateR = currR;
}

long getAverageTicks() {
    noInterrupts();
    long avg = (labs(ticksL) + labs(ticksR)) / 2;
    interrupts();
    return avg;
}

float getDistanceMm(long snapshotTicks) {
    return (float)(getAverageTicks() - snapshotTicks) / TICKS_PER_MM;
}

// ==================== IMU FUNCTIONS ====================

void initIMU() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);

    uint8_t who = readReg(REG_WHO_AM_I);
    if (who != 0x6C) {
        addr = 0x6A;
        who = readReg(REG_WHO_AM_I);
    }
    if (who != 0x6C) return false;

    writeReg(REG_CTRL3_C,  0x44); // BDU + IF_INC
    writeReg(REG_CTRL2_G,  0x7C); // 833 Hz, ±2000 dps
    writeReg(REG_CTRL1_XL, 0x00); // Accel off for max I2C speed
    return true;
}

void calibrateIMU() {
    gyroZBias = 0.0f;
    totalYawDeg = 0.0f;
    turnYawDeg = 0.0f;
    lastUs = micros();

    digitalWrite(PIN_LED3, HIGH);
    for (int i = 0; i < 600; i++) {
        sum += (double)readGyroZRaw();
        delay(2);
    }
    gyroZBias = (float)(sum / 600);
    digitalWrite(PIN_LED3, LOW);
}

void updateIMU() {
    unsigned long nowUs = micros();
    float dt = (nowUs - lastUs) / 1000000.0f;
    lastUs = nowUs;

    float rate = ((float)readGyroZRaw() - gyroZBias) * GYRO_SENS_DPS;
    if (fabs(rate) < 0.15f) rate = 0.0f;

    liveRateZ = rate;
    totalYawDeg += rate * dt;
    turnYawDeg += rate * dt;
}

// ==================== MOTOR FUNCTIONS ====================

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
    if (leftSpeed != 0) leftSpeed += (leftSpeed > 0) ? trimL : -trimL;
    if (rightSpeed != 0) rightSpeed += (rightSpeed > 0) ? trimR : -trimR;

    lastPwmL = constrain(leftSpeed, -255, 255);
    lastPwmR = constrain(rightSpeed, -255, 255);

    // Left motor
    if (lastPwmL > 0) {
        digitalWrite(PIN_AIN1, HIGH);
        digitalWrite(PIN_AIN2, LOW);
        ledcWrite(PIN_PWMA, lastPwmL);
    } else if (lastPwmL < 0) {
        digitalWrite(PIN_AIN1, LOW);
        digitalWrite(PIN_AIN2, HIGH);
        ledcWrite(PIN_PWMA, -lastPwmL);
    } else {
        digitalWrite(PIN_AIN1, HIGH);
        digitalWrite(PIN_AIN2, HIGH);
        ledcWrite(PIN_PWMA, 0);
    }

    // Right motor
    if (lastPwmR > 0) {
        digitalWrite(PIN_BIN1, HIGH);
        digitalWrite(PIN_BIN2, LOW);
        ledcWrite(PIN_PWMB, lastPwmR);
    } else if (lastPwmR < 0) {
        digitalWrite(PIN_BIN1, LOW);
        digitalWrite(PIN_BIN2, HIGH);
        ledcWrite(PIN_PWMB, -lastPwmR);
    } else {
        digitalWrite(PIN_BIN1, HIGH);
        digitalWrite(PIN_BIN2, HIGH);
        ledcWrite(PIN_PWMB, 0);
    }
}

void stopMotors() {
    lastPwmL = 0;
    lastPwmR = 0;
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, HIGH);
    ledcWrite(PIN_PWMA, 0);
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, HIGH);
    ledcWrite(PIN_PWMB, 0);
}

// ==================== WEB UI HELPER FUNCTIONS ====================

// HTML page for the dashboard
const char* htmlPage() {
    String page = "<!DOCTYPE html><html><head>";
    page += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
    page += "<title>ProjectX Component Test Dashboard</title>";
    page += "<style>";
    page += "*:box-sizing:border-box;margin:0;padding:0;";
    page += "body{background:#07090F;color:#E6EDF7;font-family:system-ui,sans-serif;padding:12px;}";
    page += "header{background:#0E1320;border:1px solid #1C253B;border-radius:12px;padding:12px 16px;margin-bottom:12px;}";
    page += "h1{font-size:1.15rem;}span{color:#00E5FF;}";
    page += ".badge{font-family:monospace;font-size:0.78rem;padding:5px 10px;border-radius:999px;background:#131B2E;border:1px solid #1C253B;}";
    page += ".grid{display:grid;grid-template-columns:350px 1fr;gap:12px;}";
    page += ".card{background:#0E1320;border:1px solid #1C253B;border-radius:12px;padding:14px;margin-bottom:12px;}";
    page += ".card h2{font-size:0.8rem;text-transform:uppercase;letter-spacing:1px;color:#7B8AB0;margin-bottom:10px;display:flex;justify-content:space-between;align-items:center;}";
    page += ".ir-bars{display:grid;grid-template-columns:repeat(16,1fr);gap:4px;height:64px;background:#080B14;padding:8px;border-radius:8px;border:1px solid #1C253B;margin-bottom:10px;}";
    page += ".ir-col{background:linear-gradient(180deg,#00E5FF,#9B7BFF);width:100%;height:4%;border-radius:3px;}";
    page += ".path-strip{font-family:monospace;font-size:0.85rem;background:#080B14;border:1px solid #1C253B;padding:8px 10px;border-radius:8px;margin-bottom:10px;color:#amber;}";
    page += ".console{height:120px;overflow-y:auto;background:#06080E;border:1px solid #1C253B;border-radius:8px;padding:8px;font-family:monospace;font-size:0.76rem;color:#A9B7D0;margin-bottom:8px;}";
    page += ".cmd-bar{display:grid;grid-template-columns:1fr 75px;gap:8px;}";
    page += "button{font-weight:700;font-size:0.82rem;padding:9px;border-radius:8px;border:1px solid #1C253B;cursor:pointer;background:#131A2B;color:#E6EDF7;}";
    page += "button:hover{border-color:#00E5FF;}";
    page += ".btn-stop{background:#FF3B5C;border-color:#FF3B5C;color:#FF3B5C;grid-column:span 2;}";
    page += ".btn-start{background:#00E676;border-color:#00E676;color:#00E676;}";
    page += ".btn-accent{border-color:#9B7BFF;color:#9B7BFF;}";
    page += ".slider-row{margin-bottom:12px;}";
    page += ".slider-head{display:flex;justify-content:space-between;font-family:monospace;font-size:0.8rem;margin-bottom:4px;}";
    page += ".slider-head span:last-child{color:#00E5FF;font-weight:700;}";
    page += ".slider-inputs{display:grid;grid-template-columns:1fr 74px;gap:8px;}";
    page += "input[type=range]{width:100%;accent-color:#00E5FF;}";
    page += "input[type=number],input[type=text]{background:#090D16;border:1px solid #1C253B;color:#E6EDF7;font-family:monospace;font-size:0.8rem;padding:5px 7px;border-radius:6px;width:100%;}";
    page += ".imu-box{display:grid;grid-template-columns:92px 1fr;gap:12px;background:#080B14;border:1px solid #1C253B;border-radius:10px;padding:10px;}";
    page += ".dial{width:86px;height:86px;border-radius:50%;border:2px solid #00E5FF;position:relative;display:flex;align-items:center;justify-content:center;}";
    page += ".needle{position:absolute;width:3px;height:35px;background:#FF3B5C;top:8px;left:50%;transform-origin:50% 35px;}";
    page += ".dial-val{font-family:monospace;font-size:0.8rem;font-weight:700;color:#00E5FF;padding:2px 4px;border-radius:4px;background:#07090F;}";
    page += ".imu-metrics{display:grid;grid-template-columns:1fr 1fr;gap:6px;font-family:monospace;font-size:0.78rem;}";
    page += ".metric{background:#0D1322;padding:6px 8px;border-radius:6px;border:1px solid #162038;}";
    page += ".metric small{display:block;color:#7B8AB0;font-size:0.68rem;}";
    page += ".charts{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:10px;}";
    page += "canvas{width:100%;height:135px;background:#080B14;border:1px solid #1C253B;border-radius:8px;display:block;}";
    page += ".ir-bar{background:linear-gradient(180deg,#00E5FF,#9B7BFF);height:4%;border-radius:3px;width:100%;margin:2px 0;}";
    page += "</style>";
    page += "</head><body>";
    page += "<header>";
    page += "<h1>PROJECT<span>X</span> // COMPONENT TEST DASHBOARD</h1>";
    page += "<div class='badge' id='statusBadge'>CONNECTING...</div>";
    page += "</header>";

    // Controls card
    page += "<div class='card'>";
    page += "<h2>Controls</h2>";
    page += "<div class='btn-grid'>";
    page += "<button class='btn-stop' onclick='sendCmd(\"stop\")'>EMERGENCY STOP</button>";
    page += "<button class='btn-start' onclick='sendCmd(\"start\")'>START</button>";
    page += "<button class='btn-accent' onclick='sendCmd(\"cal\")'>CAL IR (10s)</button>";
    page += "<button class='btn-accent' onclick='sendCmd(\"cim\")'>CAL IMU (10s)</button>";
    page += "<button class='btn-accent' onclick='sendCmd(\"status\")'>STATUS</button>";
    page += "</div>";

    // PID Tuning card
    page += "<div class='card'>";
    page += "<h2>PID Tuning</h2>";
    page += "<div class='slider-row'>";
    page += "<div class='slider-head'><span>Kp</span><span id='lbl_kp'>" + String(Kp, 4) + "</span></div>";
    page += "<div class='slider-inputs'><input type='range' id='rng_kp' min='0' max='0.5' step='0.001' value='" + String(Kp, 4) + "' oninput='sync(\"kp\",this.value)'><input type='number' id='num_kp' step='0.001' value='" + String(Kp, 4) + "' onchange='sync(\"kp\",this.value)'></div>";
    page += "</div>";
    page += "<div class='slider-row'>";
    page += "<div class='slider-head'><span>Ki</span><span id='lbl_ki'>" + String(Ki, 4) + "</span></div>";
    page += "<div class='slider-inputs'><input type='range' id='rng_ki' min='0' max='0.1' step='0.0005' value='" + String(Ki, 4) + "' oninput='sync(\"ki\",this.value)'><input type='number' id='num_ki' step='0.0005' value='" + String(Ki, 4) + "' onchange='sync(\"ki\",this.value)'></div>";
    page += "</div>";
    page += "<div class='slider-row'>";
    page += "<div class='slider-head'><span>Kd</span><span id='lbl_kd'>" + String(Kd, 4) + "</span></div>";
    page += "<div class='slider-inputs'><input type='range' id='rng_kd' min='0' max='1.0' step='0.005' value='" + String(Kd, 4) + "' oninput='sync(\"kd\",this.value)'><input type='number' id='num_kd' step='0.005' value='" + String(Kd, 4) + "' onchange='sync(\"kd\",this.value)'></div>";
    page += "</div>";
    page += "</div>";

    // Motor speed card
    page += "<div class='card'>";
    page += "<h2>Motor Speed</h2>";
    page += "<div class='slider-row'>";
    page += "<div class='slider-head'><span>Base PWM</span><span id='lbl_base'>" + String(basePwm) + "</span></div>";
    page += "<div class='slider-inputs'><input type='range' id='rng_base' min='0' max='255' step='1' value='" + String(basePwm) + "' oninput='sync(\"base\",this.value)'><input type='number' id='num_base' min='0' max='255' step='1' value='" + String(basePwm) + "' onchange='sync(\"base\",this.value)'></div>";
    page += "</div>";
    page += "</div>";

    // IR Bars card
    page += "<div class='card'>";
    page += "<h2>ARC-16 IR Array (16 Channels)</h2>";
    page += "<div class='ir-bars' id='irBars'>";
    // Will be filled by JavaScript
    page += "</div>";
    page += "</div>";

    // IMU card
    page += "<div class='card'>";
    page += "<h2>IMU Yaw & Rate</h2>";
    page += "<div class='imu-box'>";
    page += "<div class='dial'><div class='needle' id='yawNeedle'></div><div class='dial-val' id='imuYawDial'>0°</div></div>";
    page += "<div class='imu-metrics'>";
    page += "<div class='metric'><small>YAW ANGLE</small><strong id='imuYaw'>0.00°</strong></div>";
    page += "<div class='metric'><small>RATE Z</small><strong id='imuRateZ'>0.0 dps</strong></div>";
    page += "</div>";
    page += "</div>";
    page += "</div>";

    // Telemetry / Path card
    page += "<div class='card'>";
    page += "<h2>Telemetry Data</h2>";
    page += "<div class='path-strip'>LSRB PATH: <strong id='lsrbPath'>—</strong></div>";
    page += "<div class='charts'>";
    page += "<div><div class='slider-head'><span>Error</span><span id='val_err'>0</span></div><canvas id='cErr' width='400' height='135'></canvas></div>";
    page += "<div><div class='slider-head'><span>Steer</span><span id='val_steer'>0</span></div><canvas id='cSteer' width='400' height='135'></canvas></div>";
    page += "<div><div class='slider-head'><span>PWM L</span><span id='val_pwmL'>0</span></div><canvas id='cPwmL' width='400' height='135'></canvas></div>";
    page += "<div><div class='slider-head'><span>PWM R</span><span id='val_pwmR'>0</span></div><canvas id='cPwmR' width='400' height='135'></canvas></div>";
    page += "</div>";
    page += "</div>";

    // Console / Log card
    page += "<div class='card'>";
    page += "<h2>Telnet CLI Console</h2>";
    page += "<div class='console' id='logBox'></div>";
    page += "<div class='cmd-bar'><input type='text' id='cmdIn' placeholder='Telnet command...' onkeydown='if(event.key==='Enter') sendRaw()'><button onclick='sendRaw()'>SEND</button></div>";
    page += "</div>";

    page += "<script>";
    page += "const irCols = [], irWrap = document.getElementById('irBars');";
    page += "for (let i = 0; i < 16; i++) { const d = document.createElement('div'); d.className = 'ir-col'; irWrap.appendChild(d); irCols.push(d); }";
    page += "const buf = { err: [], steer: [], pwmL: [], pwmR: [] }, MAX_N = 100;";
    page += "function addPt(k, v) { buf[k].push(v); if (buf[k].length > MAX_N) buf[k].shift(); document.getElementById('val_' + k).textContent = v.toFixed(1); }";
    page += "function plot(id, arr, minY, maxY, col) { const c = document.getElementById(id), ctx = c.getContext('2d'); ctx.clearRect(0,0,c.width,c.height); ctx.strokeStyle = '#1C253B'; ctx.beginPath(); ctx.moveTo(0, c.height/2); ctx.lineTo(c.width, c.height/2); ctx.stroke(); if (arr.length < 2) return; ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.beginPath(); arr.forEach((v, i) => { const x = (i / (MAX_N - 1)) * c.width; const y = c.height - ((Math.max(minY, Math.min(maxY, v)) - minY) / (maxY - minY)) * c.height; i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y); }); ctx.stroke(); }";
    page += "setInterval(() => { plot('cErr',buf.err,-7500,7500,'#00E5FF'); plot('cSteer',buf.steer,-255,255,'#9B7BFF'); plot('cPwmL',buf.pwmL,-255,255,'#00E676'); plot('cPwmR',buf.pwmR,-255,255,'#FFAB00'); }, 50);";

    page += "const ws = new WebSocket(`ws://${location.host}/ws`);";
    page += "ws.onmessage = (e) => { const d = JSON.parse(e.data);";
    page += "if (d.status) { const b = document.getElementById('statusBadge'); b.textContent = d.status; b.style.color = d.ok ? '#00E676' : '#FFAB00'; }";
    page += "if (d.tel) { const t = d.tel; addPt('err', t.err); addPt('steer', t.str); addPt('pwmL', t.pL); addPt('pwmR', t.pR);";
    page += "document.getElementById('imuYaw').textContent = t.yaw.toFixed(2) + '°';";
    page += "document.getElementById('imuYawDial').style.transform = 'translateX(-50%) rotate(' + (-t.yaw) + 'deg)';";
    page += "document.getElementById('imuRateZ').textContent = t.rz.toFixed(1) + ' dps';";
    page += "document.getElementById('imuAccXY').textContent = `${t.ax.toFixed(2)} / ${t.ay.toFixed(2)}g`;";
    page += "document.getElementById('imuAccZ').textContent = t.az.toFixed(2) + 'g`;";
    page += "document.getElementById('lsrbPath').textContent = t.path;";
    page += "t.ir.forEach((v, i) => { if (irCols[i]) irCols[i].style.height = Math.max(4, Math.min(100, v / 10)) + '%'; });";
    page += "} if (d.log) { const box = document.getElementById('logBox'), div = document.createElement('div'); div.textContent = d.log; box.appendChild(div); box.scrollTop = box.scrollHeight; }";
    page += "};";

    page += "function sendCmd(c) { if (ws.readyState === 1) ws.send(c); }";
    page += "let tmr = {};";
    page += "function sync(p, v) { document.getElementById('rng_' + p).value = v; document.getElementById('num_' + p).value = v;";
    page += "document.getElementById('lbl_' + p).textContent = (p==='base') ? parseInt(v) : parseFloat(v).toFixed(4);";
    page += "clearTimeout(tmr[p]); tmr[p] = setTimeout(() => sendCmd(`set ${p} ${v}`), 35); }";
    page += "function sendRaw() { const i = document.getElementById('cmdIn'); if (i.value.trim()) { sendCmd(i.value.trim()); i.value = ''; } }";
    page += "</script>";

    page += "</body></html>";
    return page.c_str();
}

// ==================== TELEMETRY PROCESSING ====================

void processTelemetry(const char* payload) {
    if (strncmp(payload, "TEL|", 4) != 0) return;

    // Parse: TEL|err|steer|pwmL|pwmR|yaw|rateZ|ax|ay|az|path|ir_ch0,ir_ch1,...,ir_ch15
    char delim[] = "|";
    char* tok = strtok((char*)payload + 4, delim);

    int idx = 0;
    float values[16]; // err, steer, pwmL, pwmR, yaw, rateZ, ax, ay, az + path + 16 IR values

    while (tok && idx < 18) {
        values[idx] = atof(tok);
        tok = strtok(NULL, delim);
        idx++;
    }

    if (idx >= 6) {
        // Update PID gains from telemetry if received
        // (Master can send set commands)
    }
}

// ==================== SERIAL COMMAND HANDLER ====================

void onCommandReceived(String cmd) {
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0) return;

    char reply[128];

    if (cmd.startsWith("set kp "))        { Kp = cmd.substring(7).toFloat(); snprintf(reply, sizeof(reply), "[OK] Kp=%.4f\n", Kp); }
    else if (cmd.startsWith("set ki "))   { Ki = cmd.substring(7).toFloat(); snprintf(reply, sizeof(reply), "[OK] Ki=%.4f\n", Ki); }
    else if (cmd.startsWith("set kd "))   { Kd = cmd.substring(7).toFloat(); snprintf(reply, sizeof(reply), "[OK] Kd=%.4f\n", Kd); }
    else if (cmd.startsWith("set base ")) { basePwm = constrain(cmd.substring(9).toInt(), 0, 255); snprintf(reply, sizeof(reply), "[OK] Base=%d\n", basePwm); }
    else if (cmd == "invert")             { steerSign = -steerSign; snprintf(reply, sizeof(reply), "[OK] SteerSign=%d\n", steerSign); }
    else if (cmd == "zeroyaw")            { totalYawDeg = 0.0f; turnYawDeg = 0.0f; snprintf(reply, sizeof(reply), "[OK] Yaw=0.0\n"); }
    else if (cmd == "cal") {
        // IR calibration 10 seconds
        calibrateIRSweep();
        snprintf(reply, sizeof(reply), "[CAL] IR Calibration Done! Min Span calculated.\n");
    }
    else if (cmd == "cim") {
        // IMU calibration 10 seconds
        calibrateIMU();
        snprintf(reply, sizeof(reply), "[CAL] IMU Calibration Done! Yaw reset.\n");
    }
    else if (cmd == "start") { isArmed = true; emergencyStop = false; snprintf(reply, sizeof(reply), "[OK] System ARMED\n"); }
    else if (cmd == "stop") { isArmed = false; emergencyStop = true; stopMotors(); snprintf(reply, sizeof(reply), "[HALT] EMERGENCY STOP!\n"); }
    else if (cmd == "status") {
        // Report all component stats
        int activeCount = 0;
        for (int i = 0; i < 16; i++) if (normValues[i] > 600) activeCount++;

        long avgT = getAverageTicks();
        float dist = (avgT > 0) ? (avgT / TICKS_PER_MM) : 0;

        snprintf(reply, sizeof(reply),
            "[STATUS] Mode:%s | Arming:%d | Err:%.1f | Kp:%.2f Ki:%.2f Kd:%.2f | BasePWM:%d\n"
            "IR Active:%d/16 | Yaw:%.1f° | RateZ:%.1f dps | TicksL:%ld TicksR:%ld | DistMM:%.1f\n"
            "MotorPWM:L:%d R:%d | IRNorm:[",
            (activeMode == MODE_TEST) ? "TEST" : "COMPETITION",
            isArmed, 0.0f, Kp, Ki, Kd, basePwm, activeCount, totalYawDeg, liveRateZ, ticksL, ticksR, dist);

        for (int i = 0; i < 16; i++) {
            snprintf(reply + strlen(reply), sizeof(reply) - strlen(reply),
                "%d%s", normValues[i] > 600 ? 1 : 0, (i < 15) ? "," : "");
        }
        strcat(reply, "]\n");
        HybridComms::log(reply);
        return;
    }
    else {
        snprintf(reply, sizeof(reply), "[ERR] Cmds: cal, cim, start, stop, status, set kp/ki/kd/base <val>, invert, zeroyaw\n");
    }
    HybridComms::log(reply);
}

// ==================== SETUP ====================

void setupTestDashboard() {
    // Initialize all hardware
    pinMode(PIN_LED3, OUTPUT);
    digitalWrite(PIN_LED3, LOW);

    // Initialize IR sensors
    initIRSensors();

    // Initialize encoders
    pinMode(PIN_ENC_L_A, INPUT);
    pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT);
    pinMode(PIN_ENC_R_B, INPUT);
    prevStateL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
    prevStateR = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);

    // Initialize IMU
    initIMU();
    calibrateIMU();

    // Initialize motors
    Motors::init();

    // Initialize serial
    Serial.begin(115200);
    delay(300);

    // Start Wi-Fi AP for web dashboard
    WiFi.mode(WIFI_AP);
    WiFi.softAP("LMS_PROJECTX_AP", "projectx123");

    // Start Telnet server for CLI
    telnetServer.begin();
    telnetServer.setNoDelay(true);

    // Initial status message
    HybridComms::log("\n=========================================================");
    HybridComms::log(" [DASHBOARD] PROJECTX COMPONENT TEST READY");
    HybridComms::log("=========================================================");
    HybridComms::log("AP: LMS_PROJECTX_AP | Pass: projectx123");
    HybridComms::log("Open http://192.168.4.1 in browser for dashboard");
    HybridComms::log("Telnet: 192.168.4.1 port 23 for CLI commands\n");
}

// ==================== MAIN LOOP ====================

void loopTestDashboard() {
    // Poll telnet for commands
    HybridComms::poll();

    // Handle physical button (KEY3)
    if (digitalRead(PIN_KEY3) == HIGH) return;
    unsigned long t0 = millis();
    while (digitalRead(PIN_KEY3) == LOW) {
        if (millis() - t0 >= 1500) {
            onCommandReceived("cal");
            while (digitalRead(PIN_KEY3) == LOW) delay(10);
            return;
        }
        delay(10);
    }
    if (millis() - t0 < 40) return; // Ignore switch bounce

    // Single click toggle
    if (isArmed) {
        isArmed = false;
        emergencyStop = true;
        stopMotors();
        HybridComms::log("[KEY3] System Disarmed\n");
        return;
    }

    // Double click for new test run
    bool doubleClick = false;
    unsigned long waitStart = millis();
    while (millis() - waitStart < 320) {
        if (digitalRead(PIN_KEY3) == LOW) {
            doubleClick = true;
            while (digitalRead(PIN_KEY3) == LOW) delay(10);
            break;
        }
        delay(5);
    }

    if (doubleClick) {
        isArmed = true;
        emergencyStop = false;
        HybridComms::log("[KEY3] New Test Run STARTED\n");
    } else {
        // Single click: if path exists, keep armed; else arm for exploration
        if (!isArmed) isArmed = true;
    }

    // ==================== 500 Hz CONTROL LOOP ====================

    static unsigned long lastLoopUs = 0;
    unsigned long nowUs = micros();
    if (nowUs - lastLoopUs >= 2000) {
        lastLoopUs = nowUs;

        // Update encoders (QEM table)
        updateEncoders();

        // Update IMU
        updateIMU();

        // Read zones
        ZoneSignature z = readZonesIMU();
        currentErr = z.lineErr;

        if (!isArmed) {
            Motors::stop();
            // Heartbeat blink
            uint32_t m = millis() % 1200;
            digitalWrite(PIN_LED3, (m < 100 || (m > 220 && m < 320)) ? HIGH : LOW);
        } else {
            // PID calculation
            integralErr = constrain(integralErr + currentErr, -10000.0f, 10000.0f);
            float derivative = currentErr - prevErr;
            prevErr = currentErr;

            currentSteer = steerSign * ((Kp * currentErr) + (Ki * integralErr) + (Kd * derivative));

            // Dynamic speed boost during sprint
            int effectivePwm = basePwm;
            if (activeMode == MODE_TEST && fabs(currentErr) < 600.0f && fabs(liveRateZ) < 15.0f) {
                effectivePwm = MAX_SPRINT_PWM;
            }

            Motors::setSpeeds(effectivePwm + currentSteer, effectivePwm - currentSteer);

            // State machine based on sensor input
            if (z.activeCount >= 14) {
                // Junction detected
                seenLeftWing  = true;
                seenRightWing = true;
                // Could add junction decision logic here
            } else if (z.activeCount == 0) {
                // Dead end or off track
            }
        }
    }

    // ==================== 20 HZ TELEMETRY ====================

    static unsigned long lastTelMs = 0;
    if (millis() - lastTelMs >= 50) {
        lastTelMs = millis();

        const char* activePathStr = MazeSolver::optLen > 0 ? MazeSolver::optPath : MazeSolver::rawPath;

        // Send telemetry to cockpit
        HybridComms::sendTelemetry(currentErr, currentSteer,
            Motors::lastPwmL, Motors::lastPwmR,
            totalYawDeg, liveRateZ,
            normValues, activePathStr);
    }
}