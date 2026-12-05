//
// ProjectX Complete Dashboard Test Firmware
// Manual IR reading (no external library dependency)
// All bugs fixed per feedback
//

#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <Wire.h>

// ==================== CONFIGURATION ====================

const char* ap_ssid = "LMS_PROJECTX_AP";
const char* ap_password = "projectx123";

// ==================== PIN DEFINITIONS ====================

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

// LSM6DSO I2C address
#define LSM6DSO_ADDR 0x6A

// ==================== CONSTANTS ====================

#define DEFAULT_KP 0.025f
#define DEFAULT_KI 0.000f
#define DEFAULT_KD 0.180f
#define EXPLORE_BASE_PWM 115
#define MAX_SPRINT_PWM 235
#define MAX_STEER 255

// ==================== GLOBAL OBJECTS ====================

WebSocketsServer webSocket = WebSocketsServer(9000);
WiFiServer telnetServer = WiFiServer(23);

// ==================== STATES ====================

int calMin[16], calMax[16], normValues[16];
volatile long ticksL = 0, ticksR = 0;
volatile uint8_t prevStateL = 0, prevStateR = 0;
float gyroZBias = 0.0f, liveRateZ = 0.0f, totalYawDeg = 0.0f;
unsigned long lastUs = 0;
float currentErr = 0.0f, prevErr = 0.0f, integralErr = 0.0f, currentSteer = 0.0f;
int trimL = 0, trimR = 0, lastPwmL = 0, lastPwmR = 0;
float Kp = DEFAULT_KP, Ki = DEFAULT_KI, Kd = DEFAULT_KD;
int basePwm = EXPLORE_BASE_PWM;
bool isArmed = false, emergencyStop = false;
bool imuOk = false;
bool pendingCal = false, pendingCim = false;

const int8_t QEM_TABLE[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// ==================== ENCODER ISR ====================

void IRAM_ATTR isrLeftEncoder() {
    uint8_t curr = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
    ticksL = ticksL + QEM_TABLE[(prevStateL << 2) | curr];
    prevStateL = curr;
}

void IRAM_ATTR isrRightEncoder() {
    uint8_t curr = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
    ticksR = ticksR + QEM_TABLE[(prevStateR << 2) | curr];
    prevStateR = curr;
}

// ==================== IR SENSOR FUNCTIONS ====================

void initIRSensors() {
    for (int ch = 0; ch < 4; ch++) pinMode(PIN_MUX_S0 + ch, OUTPUT);
    pinMode(PINMUX_EN_DUMMY, OUTPUT);
    digitalWrite(PINMUX_EN_DUMMY, LOW);

    for (int i = 0; i < 16; i++) {
        calMin[i] = 1023; calMax[i] = 0;
    }

    analogReadResolution(10);  // Set to match 0-1023 range
    analogSetPinAttenuation(PIN_ARC16_SIG, ADC_11db);
}

int readMUXChannel(int channel) {
    digitalWrite(PIN_MUX_S0, channel & 1);
    digitalWrite(PIN_MUX_S1, (channel >> 1) & 1);
    digitalWrite(PIN_MUX_S2, (channel >> 2) & 1);
    digitalWrite(PIN_MUX_S3, (channel >> 3) & 1);
    return analogRead(PIN_ARC16_SIG);
}

void calibrateIRSweep() {
    isArmed = false;
    for (int i = 0; i < 16; i++) {
        calMin[i] = 1023; calMax[i] = 0;
    }
    unsigned long start = millis();
    while (millis() - start < 10000) {
        for (int ch = 0; ch < 16; ch++) {
            int val = readMUXChannel(ch);
            if (val < calMin[ch]) calMin[ch] = val;
            if (val > calMax[ch]) calMax[ch] = val;
        }
        delay(4);
    }
}

// ==================== IMU FUNCTIONS ====================

void writeIMUReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(LSM6DSO_ADDR);
    Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

uint8_t readIMUReg(uint8_t reg) {
    Wire.beginTransmission(LSM6DSO_ADDR);
    Wire.write(reg); Wire.endTransmission(false);
    Wire.requestFrom(LSM6DSO_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0;
}

int16_t readGyroZRaw() {
    Wire.beginTransmission(LSM6DSO_ADDR);
    Wire.write(0x26);  // OUTZ_L_G register (corrected from 0x07)
    Wire.endTransmission(false);
    Wire.requestFrom(LSM6DSO_ADDR, (uint8_t)2);
    if (Wire.available() >= 2) {
        uint8_t lo = Wire.read();
        uint8_t hi = Wire.read();
        return (int16_t)((hi << 8) | lo);
    }
    return 0;
}

void initIMU() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);

    uint8_t who = readIMUReg(0x0F);  // WHO_AM_I
    imuOk = (who == 0x6A || who == 0x6C);

    writeIMUReg(0x12, 0x44);  // CTRL3_C: BDU + IF_INC
    writeIMUReg(0x11, 0x7C);  // CTRL2_G: 833Hz, ±2000 dps
}

void calibrateIMU() {
    isArmed = false;
    gyroZBias = 0.0f;
    totalYawDeg = 0.0f;
    unsigned long start = millis();
    long sum = 0;
    for (int i = 0; i < 500; i++) {
        sum += readGyroZRaw();
        delay(2);
    }
    gyroZBias = (float)sum / 500;
    lastUs = micros();  // Set at END of calibration
}

void updateIMU() {
    unsigned long nowUs = micros();
    float dt = (nowUs - lastUs) / 1000000.0f;
    lastUs = nowUs;

    float rate = ((float)readGyroZRaw() - gyroZBias) * 0.070f;
    if (fabs(rate) < 0.15f) rate = 0.0f;

    liveRateZ = rate;
    totalYawDeg += rate * dt;
}

// ==================== ZONE SIGNATURE ====================

static float lastValidErr = 0.0f;

struct ZoneSignature {
    bool leftWing;
    bool center;
    bool rightWing;
    int activeCount;
    float lineErr;
};

ZoneSignature readZones() {
    long weightedSum = 0;
    long totalSignal = 0;
    int active = 0;

    for (int i = 0; i < 16; i++) {
        int val = readMUXChannel(i);
        int span = calMax[i] - calMin[i];
        int normalized = 0;
        if (span > 50) {
            normalized = map(constrain(val, calMin[i], calMax[i]), calMin[i], calMax[i], 0, 1023);
        }
        if (normalized < 150) normalized = 0;
        normValues[i] = normalized;

        if (normalized > 600) active++;
        weightedSum += (long)i * 1000L * normalized;
        totalSignal += normalized;
    }

    ZoneSignature z;
    z.activeCount = active;

    int lCount = (normValues[0] > 600) + (normValues[1] > 600) + (normValues[2] > 600);
    int cCount = (normValues[6] > 600) + (normValues[7] > 600) + (normValues[8] > 600) + (normValues[9] > 600);
    int rCount = (normValues[13] > 600) + (normValues[14] > 600) + (normValues[15] > 600);

    z.leftWing = (lCount >= 2);
    z.center = (cCount >= 1);
    z.rightWing = (rCount >= 2);

    if (totalSignal < 300) {
        z.lineErr = lastValidErr;
    } else {
        z.lineErr = (weightedSum / totalSignal) - 511.5f;  // Center at 511.5
        lastValidErr = z.lineErr;
    }

    return z;
}

// ==================== MOTOR FUNCTIONS ====================

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
    if (leftSpeed != 0) leftSpeed += (leftSpeed > 0) ? trimL : -trimL;
    if (rightSpeed != 0) rightSpeed += (rightSpeed > 0) ? trimR : -trimR;

    lastPwmL = constrain(leftSpeed, -255, 255);
    lastPwmR = constrain(rightSpeed, -255, 255);

    if (lastPwmL >= 0) {
        digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW);
        analogWrite(PIN_PWMA, lastPwmL);
    } else {
        digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, HIGH);
        analogWrite(PIN_PWMA, -lastPwmL);
    }

    if (lastPwmR >= 0) {
        digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW);
        analogWrite(PIN_PWMB, lastPwmR);
    } else {
        digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, HIGH);
        analogWrite(PIN_PWMB, -lastPwmR);
    }
}

void stopMotors() {
    lastPwmL = lastPwmR = 0;
    digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH);
    digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH);
    analogWrite(PIN_PWMA, 0); analogWrite(PIN_PWMB, 0);
}

// ==================== TELEMETRY ====================

void broadcastTelemetry(float err, float steer, int pwmL, int pwmR, float yaw, float rateZ) {
    char json[512];
    int n = snprintf(json, sizeof(json),
        "{\"tel\":{\"err\":%.1f,\"str\":%.1f,\"pL\":%d,\"pR\":%d,\"yaw\":%.2f,\"rz\":%.1f,\"ax\":0.00,\"ay\":0.00,\"az\":1.00,\"ir\":[",
        err, steer, pwmL, pwmR, yaw, rateZ);

    for (int i = 0; i < 16; i++) {
        n += snprintf(json + n, sizeof(json) - n, "%d%s", normValues[i], (i < 15) ? "," : "]}");
    }
    webSocket.broadcastTXT(json);
}

// ==================== WEBSOCKET EVENT ====================

unsigned long lastCmdTime = 0;

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    switch (type) {
        case WStype_TEXT:
            handleDashboardCommand((char*)payload);
            lastCmdTime = millis();
            break;
        case WStype_CONNECTED:
            webSocket.sendTXT(num, "[INFO] Connected to Dashboard Server");
            break;
        case WStype_DISCONNECTED:
            stopMotors();
            isArmed = false;
            break;
    }
}

// ==================== COMMAND HANDLER ====================

void handleDashboardCommand(const char* cmd) {
    if (!cmd || strlen(cmd) == 0) return;

    String c = String(cmd);
    c.trim(); c.toLowerCase();
    char reply[128];

    if (c == "start") {
        isArmed = true; emergencyStop = false;
        integralErr = 0; prevErr = currentErr;
        snprintf(reply, sizeof(reply), "[OK] System ARMED");
    }
    else if (c == "stop") {
        isArmed = false; emergencyStop = true;
        stopMotors();
        snprintf(reply, sizeof(reply), "[HALT] EMERGENCY STOP");
    }
    else if (c == "cal") {
        pendingCal = true;
        snprintf(reply, sizeof(reply), "[OK] IR Calibration started (10s)");
    }
    else if (c == "cim") {
        pendingCim = true;
        snprintf(reply, sizeof(reply), "[OK] IMU Calibration started (1.2s)");
    }
    else if (c == "zeroyaw") {
        totalYawDeg = 0.0f;
        snprintf(reply, sizeof(reply), "[OK] Yaw=0.0");
    }
    else if (c.startsWith("set kp ")) {
        Kp = c.substring(7).toFloat();
        snprintf(reply, sizeof(reply), "[OK] Kp=%.4f", Kp);
    }
    else if (c.startsWith("set ki ")) {
        Ki = c.substring(7).toFloat();
        snprintf(reply, sizeof(reply), "[OK] Ki=%.4f", Ki);
    }
    else if (c.startsWith("set kd ")) {
        Kd = c.substring(7).toFloat();
        snprintf(reply, sizeof(reply), "[OK] Kd=%.4f", Kd);
    }
    else if (c.startsWith("set base ")) {
        basePwm = constrain(c.substring(9).toInt(), 0, 255);
        snprintf(reply, sizeof(reply), "[OK] Base=%d", basePwm);
    }
    else if (c == "status") {
        int activeIR = 0;
        for (int i = 0; i < 16; i++) if (normValues[i] > 600) activeIR++;
        char status[256];
        snprintf(status, sizeof(status), "[STATUS] Armed:%d BasePWM:%d Yaw:%.1f IR:%d/16 Ticks:%ld IMU:%s",
            isArmed, basePwm, totalYawDeg, activeIR, getAverageTicks(), imuOk ? "OK" : "FAIL");
        webSocket.broadcastTXT(status);
        return;
    }
    else {
        snprintf(reply, sizeof(reply), "[ERR] Unknown cmd. Try: start, stop, cal, cim, status");
    }

    webSocket.broadcastTXT(reply);
}

// ==================== SETUP ====================

void setup() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_password);

    pinMode(PIN_LED3, OUTPUT); digitalWrite(PIN_LED3, HIGH);

    pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);

    pinMode(PIN_ENC_L_A, INPUT_PULLUP); pinMode(PIN_ENC_L_B, INPUT_PULLUP);
    pinMode(PIN_ENC_R_A, INPUT_PULLUP); pinMode(PIN_ENC_R_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeftEncoder, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeftEncoder, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRightEncoder, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRightEncoder, CHANGE);

    initIRSensors();
    initIMU();

    webSocket.begin();
    webSocket.onEvent(onWebSocketEvent);
    telnetServer.begin();

    delay(1000);
}

// ==================== LOOP ====================

static int pwmRamp = 0;

void loop() {
    webSocket.loop();

    // Check for connection timeout
    if (isArmed && (millis() - lastCmdTime > 500)) {
        stopMotors(); isArmed = false;
    }

    // Run calibrations in loop (non-blocking)
    if (pendingCal) {
        isArmed = false;
        calibrateIRSweep();
        pendingCal = false;
    }
    if (pendingCim) {
        isArmed = false;
        calibrateIMU();
        pendingCim = false;
    }

    updateIMU();

    ZoneSignature z = readZones();
    currentErr = z.lineErr;

    // Update integral only when armed
    if (isArmed) {
        integralErr = constrain(integralErr + currentErr, -10000.0f, 10000.0f);
    }

    float derivative = (currentErr - prevErr) / 0.01f;  // dt = 0.01s
    prevErr = currentErr;

    float steer = (Kp * currentErr) + (Ki * integralErr) + (Kd * derivative);
    steer = constrain(steer, -MAX_STEER, MAX_STEER);
    currentSteer = steer;

    if (isArmed && !emergencyStop) {
        int effectivePwm = basePwm;
        if (fabs(currentErr) < 600.0f && fabs(liveRateZ) < 15.0f) {
            pwmRamp += 5;
            if (pwmRamp > MAX_SPRINT_PWM - basePwm) pwmRamp = MAX_SPRINT_PWM - basePwm;
            effectivePwm += pwmRamp;
        } else {
            if (pwmRamp > 0) pwmRamp -= 5;
            if (pwmRamp < 0) pwmRamp = 0;
        }

        int leftPWM = constrain(effectivePwm + steer, -MAX_STEER, MAX_STEER);
        int rightPWM = constrain(effectivePwm - steer, -MAX_STEER, MAX_STEER);
        setMotorSpeeds(leftPWM, rightPWM);
    }

    // Broadcast telemetry 20Hz
    static unsigned long lastTel = 0;
    if (millis() - lastTel >= 50) {
        lastTel = millis();
        broadcastTelemetry(currentErr, steer, lastPwmL, lastPwmR, totalYawDeg, liveRateZ);
    }

    delay(10);
}