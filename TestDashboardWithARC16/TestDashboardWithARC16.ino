// ProjectX Dashboard Test Firmware - ARC-16 library version (ARC16 returns 0-1023)
#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <Wire.h>
#include <ARC16.h>

const char* ap_ssid = "LMS_PROJECTX_AP";
const char* ap_password = "projectx123";

#define PIN_MUX_S0 5
#define PIN_MUX_S1 18
#define PIN_MUX_S2 19
#define PIN_MUX_S3 23
#define PIN_ARC16_SIG 33
#define PIN_MUX_EN_DUMMY 13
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

#define DEFAULT_KP 0.025f
#define DEFAULT_KI 0.000f
#define DEFAULT_KD 0.180f
#define EXPLORE_BASE_PWM 115
#define MAX_SPRINT_PWM 235
#define MAX_STEER 255
#define HEARTBEAT_MS 500

struct ZoneSignature { bool leftWing, center, rightWing; int activeCount; float lineErr; };

WebSocketsServer webSocket = WebSocketsServer(9000);
ARC16 sensors;

int calMin[16], calMax[16], normValues[16], rawIR[16];   // rawIR = uncalibrated sensor readings
volatile long ticksL = 0, ticksR = 0;
volatile uint8_t prevStateL = 0, prevStateR = 0;
float gyroZBias = 0, liveRateZ = 0, totalYawDeg = 0;
unsigned long lastUs = 0, lastCmdTime = 0;
float currentErr = 0, prevErr = 0, integralErr = 0, currentSteer = 0, lastValidErr = 0;
int trimL = 0, trimR = 0, lastPwmL = 0, lastPwmR = 0, pwmRamp = 0;
float Kp = DEFAULT_KP, Ki = DEFAULT_KI, Kd = DEFAULT_KD;
int basePwm = EXPLORE_BASE_PWM;
bool isArmed = false, emergencyStop = false, imuOk = false;
bool pendingCal = false, pendingCim = false;
uint8_t imuAddr = 0x6A, imuWho = 0;

const int8_t QEM_TABLE[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

void handleDashboardCommand(const char* cmd);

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

// ---------- IR (only this block differs from the manual-MUX version) ----------
void initIRSensors() {
    analogReadResolution(10);  // ESP32 default is 12-bit; ARC16 expects 0-1023
    analogSetPinAttenuation(PIN_ARC16_SIG, ADC_11db);
    int sel[4] = {PIN_MUX_S0, PIN_MUX_S1, PIN_MUX_S2, PIN_MUX_S3};
    sensors.begin(sel, PIN_MUX_EN_DUMMY, PIN_ARC16_SIG);
}
void readRaw(int* raw) { sensors.read(raw); }
// ---------- end IR block ----------

void resetCal() { for (int i = 0; i < 16; i++) { calMin[i] = 1023; calMax[i] = 0; } }

void stopMotors() {
    lastPwmL = lastPwmR = 0;
    digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH);
    digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH);
    analogWrite(PIN_PWMA, 0); analogWrite(PIN_PWMB, 0);
}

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

// ---------- Zones / line error ----------

ZoneSignature readZones() {
    int* raw = rawIR;
    readRaw(raw);
    long weightedSum = 0, totalSignal = 0;
    int active = 0;
    for (int i = 0; i < 16; i++) {
        int span = calMax[i] - calMin[i];
        int val = 0;
        if (span > 50) val = map(constrain(raw[i], calMin[i], calMax[i]), calMin[i], calMax[i], 0, 1023);
        if (val < 150) val = 0;
        normValues[i] = val;
        if (val > 600) active++;
        weightedSum += (long)i * 1000L * val;
        totalSignal += val;
    }
    ZoneSignature z;
    z.activeCount = active;
    z.leftWing  = ((normValues[0] > 600) + (normValues[1] > 600) + (normValues[2] > 600)) >= 2;
    z.center    = ((normValues[6] > 600) + (normValues[7] > 600) + (normValues[8] > 600) + (normValues[9] > 600)) >= 1;
    z.rightWing = ((normValues[13] > 600) + (normValues[14] > 600) + (normValues[15] > 600)) >= 2;
    if (totalSignal < 300) {
        z.lineErr = lastValidErr;  // line lost: keep last direction
    } else {
        z.lineErr = ((float)weightedSum / (float)totalSignal) - 7500.0f;  // 16 sensors * 1000 spacing, center 7500
        lastValidErr = z.lineErr;
    }
    return z;
}

// ---------- Motors ----------
void setMotorSpeeds(int l, int r) {
    if (l != 0) l += (l > 0) ? trimL : -trimL;
    if (r != 0) r += (r > 0) ? trimR : -trimR;
    lastPwmL = constrain(l, -255, 255);
    lastPwmR = constrain(r, -255, 255);
    digitalWrite(PIN_AIN1, lastPwmL >= 0); digitalWrite(PIN_AIN2, lastPwmL < 0);
    analogWrite(PIN_PWMA, abs(lastPwmL));
    digitalWrite(PIN_BIN1, lastPwmR >= 0); digitalWrite(PIN_BIN2, lastPwmR < 0);
    analogWrite(PIN_PWMB, abs(lastPwmR));
}

// ---------- Telemetry ----------
void broadcastTelemetry(float err, float steer, int pwmL, int pwmR, float yaw, float rateZ) {
    char json[512];
    int n = snprintf(json, sizeof(json),
        "{\"tel\":{\"err\":%.1f,\"str\":%.1f,\"pL\":%d,\"pR\":%d,\"yaw\":%.2f,\"rz\":%.1f,\"ir\":[",
        err, steer, pwmL, pwmR, yaw, rateZ);
    for (int i = 0; i < 16; i++)
        n += snprintf(json + n, sizeof(json) - n, "%d%s", normValues[i], (i < 15) ? "," : "],\"raw\":[");
    for (int i = 0; i < 16; i++)
        n += snprintf(json + n, sizeof(json) - n, "%d%s", rawIR[i], (i < 15) ? "," : "]}}");
    webSocket.broadcastTXT(json);
}

// ---------- Commands ----------
void handleDashboardCommand(const char* cmd) {
    if (!cmd || !*cmd) return;
    String c = String(cmd);
    c.trim(); c.toLowerCase();
    if (c == "ping") return;  // heartbeat, silent
    char reply[128];

    if (c == "start") {
        isArmed = true; emergencyStop = false;
        integralErr = 0; prevErr = currentErr; pwmRamp = 0;
        lastCmdTime = millis();
        snprintf(reply, sizeof(reply), "[OK] System ARMED");
    } else if (c == "stop") {
        isArmed = false; emergencyStop = true;
        stopMotors();
        snprintf(reply, sizeof(reply), "[HALT] EMERGENCY STOP");
    } else if (c == "cal") {
        pendingCal = true;
        snprintf(reply, sizeof(reply), "[OK] IR calibration started (10s) - sweep sensors over line");
    } else if (c == "cim") {
        pendingCim = true;
        snprintf(reply, sizeof(reply), "[OK] IMU calibration started - keep robot still");
    } else if (c == "zeroyaw") {
        totalYawDeg = 0;
        snprintf(reply, sizeof(reply), "[OK] Yaw=0.0");
    } else if (c.startsWith("set kp "))   { Kp = c.substring(7).toFloat(); snprintf(reply, sizeof(reply), "[OK] Kp=%.4f", Kp); }
    else if (c.startsWith("set ki "))     { Ki = c.substring(7).toFloat(); snprintf(reply, sizeof(reply), "[OK] Ki=%.4f", Ki); }
    else if (c.startsWith("set kd "))     { Kd = c.substring(7).toFloat(); snprintf(reply, sizeof(reply), "[OK] Kd=%.4f", Kd); }
    else if (c.startsWith("set base "))   { basePwm = constrain((int)c.substring(9).toInt(), 0, 255); snprintf(reply, sizeof(reply), "[OK] Base=%d", basePwm); }
    else if (c == "status") {
        int act = 0;
        for (int i = 0; i < 16; i++) if (normValues[i] > 600) act++;
        char s[200];
        snprintf(s, sizeof(s), "[STATUS] Armed:%d Base:%d Yaw:%.1f IR:%d/16 Ticks:%ld IMU:%s(0x%02X@0x%02X) Kp:%.3f Ki:%.3f Kd:%.3f",
                 isArmed, basePwm, totalYawDeg, act, getAverageTicks(), imuOk ? "OK" : "FAIL", imuWho, imuAddr, Kp, Ki, Kd);
        webSocket.broadcastTXT(s);
        return;
    } else {
        snprintf(reply, sizeof(reply), "[ERR] Unknown cmd. Try: start stop cal cim zeroyaw status set kp|ki|kd|base <v>");
    }
    webSocket.broadcastTXT(reply);
}

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
    switch (type) {
        case WStype_TEXT:
            lastCmdTime = millis();
            handleDashboardCommand((char*)payload);
            break;
        case WStype_CONNECTED:
            webSocket.sendTXT(num, "[INFO] Connected to Dashboard Server");
            break;
        case WStype_DISCONNECTED:
            stopMotors(); isArmed = false;
            break;
        default: break;
    }
}

// ---------- Setup / Loop ----------
void setup() {
    Serial.begin(115200);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_password);

    pinMode(PIN_LED3, OUTPUT); digitalWrite(PIN_LED3, HIGH);
    pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
    stopMotors();

    pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRight, CHANGE);

    resetCal();
    for (int i = 0; i < 16; i++) { calMin[i] = 100; calMax[i] = 900; }  // defaults until 'cal'
    initIRSensors();
    initIMU();

    webSocket.begin();
    webSocket.onEvent(onWebSocketEvent);

    Serial.printf("AP: %s  IP: %s  WS port 9000\n", ap_ssid, WiFi.softAPIP().toString().c_str());
    Serial.printf("IMU: %s  WHO_AM_I=0x%02X  addr=0x%02X\n", imuOk ? "OK" : "NOT FOUND", imuWho, imuAddr);
    delay(500);
    if (imuOk) calibrateIMU();  // robot must be still at boot
    lastUs = micros();
}

void loop() {
    webSocket.loop();

    if (isArmed && millis() - lastCmdTime > HEARTBEAT_MS) { stopMotors(); isArmed = false; }

    if (pendingCal) { pendingCal = false; isArmed = false; stopMotors(); calibrateIRSweep(); webSocket.broadcastTXT("[OK] IR calibration done"); }
    if (pendingCim) {
        pendingCim = false; isArmed = false; stopMotors();
        if (!imuOk) initIMU();  // retry detection (hot-plug)
        if (imuOk) { calibrateIMU(); webSocket.broadcastTXT("[OK] IMU calibration done"); }
        else webSocket.broadcastTXT("[ERR] IMU not found at 0x6A/0x6B - check SDA21 SCL22 3V3 GND");
    }

    updateIMU();

    ZoneSignature z = readZones();
    currentErr = z.lineErr;

    if (isArmed) integralErr = constrain(integralErr + currentErr, -10000.0f, 10000.0f);
    float derivative = currentErr - prevErr;  // per-loop derivative (Kd tuned for this)
    prevErr = currentErr;
    float steer = constrain(Kp * currentErr + Ki * integralErr + Kd * derivative, -(float)MAX_STEER, (float)MAX_STEER);
    currentSteer = steer;

    if (isArmed && !emergencyStop) {
        int eff = basePwm;
        if (fabs(currentErr) < 600.0f && fabs(liveRateZ) < 15.0f) pwmRamp = min(pwmRamp + 5, max(0, MAX_SPRINT_PWM - basePwm));
        else pwmRamp = max(pwmRamp - 5, 0);
        eff += pwmRamp;
        setMotorSpeeds(constrain((int)(eff + steer), -255, 255), constrain((int)(eff - steer), -255, 255));
    }

    static unsigned long lastTel = 0;
    if (millis() - lastTel >= 50) {
        lastTel = millis();
        broadcastTelemetry(currentErr, steer, lastPwmL, lastPwmR, totalYawDeg, liveRateZ);
    }
    delay(10);
}
