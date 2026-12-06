// ROBOT DRIVE TEST - motors run from dashboard commands, fully independent of sensors.
// Sensors (IR, IMU, encoders) are only READ and shown on the dashboard; a sensor fault can't stop driving.
#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <Wire.h>

const char* ap_ssid = "LMS_PROJECTX_AP";
const char* ap_password = "projectx123";

#define PIN_MUX_S0 5
#define PIN_MUX_S1 18
#define PIN_MUX_S2 19
#define PIN_MUX_S3 23
#define PIN_ARC16_SIG 33
#define PINMUX_EN_DUMMY 13
#define PIN_ENC_L_A 39
#define PIN_ENC_L_B 36
#define PIN_ENC_R_A 34
#define PIN_ENC_R_B 35
#define PIN_PWMA 14
#define PIN_AIN1 26
#define PIN_AIN2 27
#define PIN_PWMB 32
#define PIN_BIN1 25
#define PIN_BIN2 17
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22
#define PIN_LED3 4

#define INVERT_L false   // flip if the left wheel runs backwards on 'fwd'
#define INVERT_R false   // flip if the right wheel runs backwards on 'fwd'
#define HEARTBEAT_MS 500
#define RAMP_STEP 25     // PWM change per loop (soft start, avoids brownout)

WebSocketsServer webSocket = WebSocketsServer(9000);

int calMin[16], calMax[16], normValues[16];
volatile long ticksL = 0, ticksR = 0;
volatile uint8_t prevStateL = 0, prevStateR = 0;
const int8_t QEM_TABLE[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
float gyroZBias = 0, liveRateZ = 0, totalYawDeg = 0;
unsigned long lastUs = 0, lastCmdTime = 0;
bool imuOk = false, pendingCal = false, pendingCim = false;
uint8_t imuAddr = 0x6A, imuWho = 0;
float Kp = 0.025f, Ki = 0.0f, Kd = 0.18f;   // stored/echoed only (no PID while driving manually)
int driveSpd = 120, tgtL = 0, tgtR = 0, curL = 0, curR = 0;

// ---------- Encoders (GPIO34-39 have NO internal pull-ups: use external) ----------
void IRAM_ATTR isrLeft() {
    uint8_t c = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
    ticksL += QEM_TABLE[(prevStateL << 2) | c];
    prevStateL = c;
}
void IRAM_ATTR isrRight() {
    uint8_t c = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
    ticksR += QEM_TABLE[(prevStateR << 2) | c];
    prevStateR = c;
}
long getAverageTicks() {
    noInterrupts();
    long a = (labs(ticksL) + labs(ticksR)) / 2;
    interrupts();
    return a;
}

// ---------- IR (manual 16-ch MUX) ----------
const int MUX_PINS[4] = {PIN_MUX_S0, PIN_MUX_S1, PIN_MUX_S2, PIN_MUX_S3};
void initIRSensors() {
    for (int i = 0; i < 4; i++) pinMode(MUX_PINS[i], OUTPUT);
    pinMode(PINMUX_EN_DUMMY, OUTPUT);
    digitalWrite(PINMUX_EN_DUMMY, LOW);
    analogReadResolution(10);
    analogSetPinAttenuation(PIN_ARC16_SIG, ADC_11db);
}
void readRaw(int* raw) {
    for (int ch = 0; ch < 16; ch++) {
        for (int b = 0; b < 4; b++) digitalWrite(MUX_PINS[b], (ch >> b) & 1);
        delayMicroseconds(10);  // MUX settle
        analogRead(PIN_ARC16_SIG);  // discard
        raw[ch] = analogRead(PIN_ARC16_SIG);
    }
}
void resetCal() { for (int i = 0; i < 16; i++) { calMin[i] = 1023; calMax[i] = 0; } }

void calibrateIRSweep() {
    resetCal();
    unsigned long t = millis();
    int raw[16];
    while (millis() - t < 10000) {
        readRaw(raw);
        for (int i = 0; i < 16; i++) {
            if (raw[i] < calMin[i]) calMin[i] = raw[i];
            if (raw[i] > calMax[i]) calMax[i] = raw[i];
        }
        webSocket.loop();  // keep connection alive
        delay(4);
    }
}

// ---------- IMU ----------
void writeIMUReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(imuAddr);
    Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
uint8_t readIMUReg(uint8_t reg) {
    Wire.beginTransmission(imuAddr);
    Wire.write(reg); Wire.endTransmission(false);
    Wire.requestFrom(imuAddr, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0;
}
int16_t readGyroZRaw() {
    Wire.beginTransmission(imuAddr);
    Wire.write(0x26);  // OUTZ_L_G
    Wire.endTransmission(false);
    Wire.requestFrom(imuAddr, (uint8_t)2);
    if (Wire.available() >= 2) {
        uint8_t lo = Wire.read(), hi = Wire.read();
        return (int16_t)((hi << 8) | lo);
    }
    return 0;
}
void initIMU() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(100000);  // slow for probing; tolerant of weak pull-ups
    imuOk = false;
    delay(20);
    const uint8_t addrs[2] = {0x6A, 0x6B};  // SA0 low / high
    for (int a = 0; a < 2 && !imuOk; a++) {
        imuAddr = addrs[a];
        imuWho = readIMUReg(0x0F);
        // LSM6DS3=0x69, DSL/DS3TR-C=0x6A, DSO/DSOX=0x6C, DSR=0x6B, DSV=0x70
        imuOk = (imuWho == 0x69 || imuWho == 0x6A || imuWho == 0x6B || imuWho == 0x6C || imuWho == 0x70);
    }
    if (!imuOk) return;
    writeIMUReg(0x12, 0x01);  // software reset
    delay(20);
    writeIMUReg(0x12, 0x44);  // BDU + IF_INC
    writeIMUReg(0x11, 0x7C);  // gyro 833Hz, 2000dps
    delay(50);
    Wire.setClock(400000);
}
void calibrateIMU() {
    gyroZBias = 0; totalYawDeg = 0;
    long sum = 0;
    for (int i = 0; i < 500; i++) {
        sum += readGyroZRaw();
        webSocket.loop();
        delay(2);
    }
    gyroZBias = (float)sum / 500;
    lastUs = micros();
}
void updateIMU() {
    if (!imuOk) { liveRateZ = 0; return; }  // no IMU wired: skip I2C polling
    unsigned long now = micros();
    float dt = (now - lastUs) / 1e6f;
    lastUs = now;
    float rate = ((float)readGyroZRaw() - gyroZBias) * 0.070f;
    if (fabs(rate) < 0.15f) rate = 0;
    liveRateZ = rate;
    totalYawDeg += rate * dt;
}


// ---------- Motors ----------
void motorWrite(int l, int r) {
    if (INVERT_L) l = -l;
    if (INVERT_R) r = -r;
    l = constrain(l, -255, 255); r = constrain(r, -255, 255);
    digitalWrite(PIN_AIN1, l >= 0); digitalWrite(PIN_AIN2, l < 0); analogWrite(PIN_PWMA, abs(l));
    digitalWrite(PIN_BIN1, r >= 0); digitalWrite(PIN_BIN2, r < 0); analogWrite(PIN_PWMB, abs(r));
}
void stopMotors() {
    tgtL = tgtR = curL = curR = 0;
    digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH);
    digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH);
    analogWrite(PIN_PWMA, 0); analogWrite(PIN_PWMB, 0);
}

// ---------- Display-only line error (never used for driving) ----------
float readLineErr() {
    int raw[16]; readRaw(raw);
    long ws = 0, ts = 0;
    for (int i = 0; i < 16; i++) {
        int span = calMax[i] - calMin[i], v = 0;
        if (span > 50) v = map(constrain(raw[i], calMin[i], calMax[i]), calMin[i], calMax[i], 0, 1023);
        if (v < 150) v = 0;
        normValues[i] = v;
        ws += (long)i * 1000L * v; ts += v;
    }
    return ts < 300 ? 0.0f : (float)ws / (float)ts - 7500.0f;
}

void snapTicks(long& a, long& b) { noInterrupts(); a = ticksL; b = ticksR; interrupts(); }

void broadcastTelemetry(float err) {
    long eL, eR; snapTicks(eL, eR);
    char json[512];
    int n = snprintf(json, sizeof(json),
        "{\"tel\":{\"err\":%.1f,\"str\":0,\"pL\":%d,\"pR\":%d,\"yaw\":%.2f,\"rz\":%.1f,\"imu\":%d,\"eL\":%ld,\"eR\":%ld,\"ir\":[",
        err, curL, curR, totalYawDeg, liveRateZ, imuOk ? 1 : 0, eL, eR);
    for (int i = 0; i < 16; i++)
        n += snprintf(json + n, sizeof(json) - n, "%d%s", normValues[i], (i < 15) ? "," : "]}}");
    webSocket.broadcastTXT(json);
}

// ---------- Commands ----------
void handleCmd(const char* cmd) {
    String c = String(cmd); c.trim(); c.toLowerCase();
    if (c == "ping") return;
    char r[220];
    if (c == "fwd")        { tgtL = driveSpd;  tgtR = driveSpd;  snprintf(r, sizeof(r), "[MOVE] forward %d", driveSpd); }
    else if (c == "back")  { tgtL = -driveSpd; tgtR = -driveSpd; snprintf(r, sizeof(r), "[MOVE] backward %d", driveSpd); }
    else if (c == "left")  { tgtL = -driveSpd; tgtR = driveSpd;  snprintf(r, sizeof(r), "[MOVE] turn left"); }
    else if (c == "right") { tgtL = driveSpd;  tgtR = -driveSpd; snprintf(r, sizeof(r), "[MOVE] turn right"); }
    else if (c == "stop")  { stopMotors(); snprintf(r, sizeof(r), "[HALT] stopped"); }
    else if (c == "start") snprintf(r, sizeof(r), "[INFO] drive-test mode: use arrows / WASD");
    else if (c == "cal")   { pendingCal = true; snprintf(r, sizeof(r), "[OK] IR calibration (10s) - sweep sensors"); }
    else if (c == "cim")   { pendingCim = true; snprintf(r, sizeof(r), "[OK] IMU calibration - keep still"); }
    else if (c == "zeroyaw") { totalYawDeg = 0; snprintf(r, sizeof(r), "[OK] Yaw=0"); }
    else if (c == "zeroenc") { noInterrupts(); ticksL = ticksR = 0; interrupts(); snprintf(r, sizeof(r), "[OK] Encoders zeroed"); }
    else if (c.startsWith("set base ") || c.startsWith("set speed ")) {
        driveSpd = constrain((int)c.substring(c.lastIndexOf(' ') + 1).toInt(), 0, 255);
        snprintf(r, sizeof(r), "[OK] Speed=%d", driveSpd);
    }
    else if (c.startsWith("set kp ")) { Kp = c.substring(7).toFloat(); snprintf(r, sizeof(r), "[OK] Kp=%.4f (stored; unused in manual drive)", Kp); }
    else if (c.startsWith("set ki ")) { Ki = c.substring(7).toFloat(); snprintf(r, sizeof(r), "[OK] Ki=%.4f (stored; unused in manual drive)", Ki); }
    else if (c.startsWith("set kd ")) { Kd = c.substring(7).toFloat(); snprintf(r, sizeof(r), "[OK] Kd=%.4f (stored; unused in manual drive)", Kd); }
    else if (c.startsWith("set ")) snprintf(r, sizeof(r), "[ERR] unknown param. use: set base|kp|ki|kd <n>");
    else if (c == "status") {
        int act = 0; for (int i = 0; i < 16; i++) if (normValues[i] > 600) act++;
        long a, b; snapTicks(a, b);
        snprintf(r, sizeof(r), "[STATUS] Spd:%d Yaw:%.1f IR:%d/16 EncL:%ld EncR:%ld IMU:%s(0x%02X@0x%02X) Kp:%.3f Ki:%.3f Kd:%.3f",
                 driveSpd, totalYawDeg, act, a, b, imuOk ? "OK" : "FAIL", imuWho, imuAddr, Kp, Ki, Kd);
    }
    else snprintf(r, sizeof(r), "[ERR] Unknown. fwd back left right stop cal cim zeroyaw zeroenc status set base <n>");
    webSocket.broadcastTXT(r);
}

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
    if (type == WStype_TEXT) { lastCmdTime = millis(); handleCmd((char*)payload); }
    else if (type == WStype_CONNECTED) webSocket.sendTXT(num, "[INFO] Connected - drive test");
    else if (type == WStype_DISCONNECTED) stopMotors();
}

// ---------- Setup / Loop ----------
void setup() {
    Serial.begin(115200);
    pinMode(PIN_LED3, OUTPUT); digitalWrite(PIN_LED3, HIGH);
    pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
    stopMotors();

    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_password);
    webSocket.begin();
    webSocket.onEvent(onWebSocketEvent);   // motors + comms are up before any sensor init
    Serial.printf("AP: %s  IP: %s  WS port 9000\n", ap_ssid, WiFi.softAPIP().toString().c_str());

    pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRight, CHANGE);

    for (int i = 0; i < 16; i++) { calMin[i] = 100; calMax[i] = 900; }
    initIRSensors();
    initIMU();
    Serial.printf("IMU: %s  WHO_AM_I=0x%02X  addr=0x%02X\n", imuOk ? "OK" : "NOT FOUND", imuWho, imuAddr);
    if (imuOk) calibrateIMU();   // keep robot still at boot
    lastUs = micros();
}

void loop() {
    webSocket.loop();

    // failsafe: moving but no command/heartbeat -> stop
    if ((tgtL || tgtR) && millis() - lastCmdTime > HEARTBEAT_MS) stopMotors();

    // soft-start ramp toward target
    if (curL != tgtL || curR != tgtR) {
        curL += constrain(tgtL - curL, -RAMP_STEP, RAMP_STEP);
        curR += constrain(tgtR - curR, -RAMP_STEP, RAMP_STEP);
        motorWrite(curL, curR);
    }

    if (pendingCal) { pendingCal = false; stopMotors(); calibrateIRSweep(); webSocket.broadcastTXT("[OK] IR calibration done"); }
    if (pendingCim) {
        pendingCim = false; stopMotors();
        if (!imuOk) initIMU();
        if (imuOk) { calibrateIMU(); webSocket.broadcastTXT("[OK] IMU calibration done"); }
        else webSocket.broadcastTXT("[ERR] IMU not found at 0x6A/0x6B - check SDA21 SCL22 3V3 GND");
    }

    updateIMU();
    float err = readLineErr();

    static unsigned long lastTel = 0;
    if (millis() - lastTel >= 50) { lastTel = millis(); broadcastTelemetry(err); }
    delay(5);
}
