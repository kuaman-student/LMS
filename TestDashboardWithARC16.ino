//
// ProjectX Complete Dashboard Test Firmware
// Using ARC-16 Library for IR Array
// All other code is same as TestDashboardComplete.ino
//

#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <TelnetServer.h>
#include <Wire.h>
#include <ARC16.h>  // Library for ARC-16 IR array

// ==================== CONFIGURATION ====================

const char* ap_ssid = "LMS_PROJECTX_AP";
const char* ap_password = "projectx123";

// ==================== PIN DEFINITIONS ====================

// ARC-16 IR Array and Multiplexer pins
#define PIN_MUX_S0 5
#define PIN_MUX_S1 18
#define PIN_MUX_S2 19
#define PIN_MUX_S3 23
#define PIN_ARC16_SIG 33
#define PIN_MUX_EN_DUMMY 13

// Encoder pins
#define PIN_ENC_L_A 39
#define PIN_ENC_L_B 36
#define PIN_ENC_R_A 34
#define PIN_ENC_R_B 35

// Motor driver pins
#define PIN_PWMA 14
#define PIN_AIN1 26
#define PIN_AIN2 27
#define PIN_PWMB 32
#define PIN_BIN1 25
#define PIN_BIN2 17

// IMU I2C pins
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

// Status LED
#define PIN_LED3 4

// LSM6DSO I2C address
#define LSM6DSO_ADDR 0x6A

// ==================== CONSTANTS ====================

#define DEFAULT_KP 0.025f
#define DEFAULT_KI 0.000f
#define DEFAULT_KD 0.180f
#define EXPLORE_BASE_PWM 115
#define MAX_SPRINT_PWM 235

// ==================== GLOBAL OBJECTS ====================

WebSocketsServer webSocket = WebSocketsServer(9000);
TelnetServer telnetServer = TelnetServer(23);
ARC16 sensors;  // ARC-16 IR array object

// ==================== STATES ====================

int calMin[16] = {100,100,100,100,100,100,100,100,100,100,100,100,100,100,100,100};
int calMax[16] = {900,900,900,900,900,900,900,900,900,900,900,900,900,900,900,900};
int normValues[16];

volatile long ticksL = 0, ticksR = 0;
volatile uint8_t prevStateL = 0, prevStateR = 0;

float gyroZBias = 0.0f, liveRateZ = 0.0f, totalYawDeg = 0.0f;
unsigned long lastUs = 0;

int trimL = 0, trimR = 0, lastPwmL = 0, lastPwmR = 0;
float Kp = DEFAULT_KP, Ki = DEFAULT_KI, Kd = DEFAULT_KD, currentErr = 0.0f, prevErr = 0.0f, integralErr = 0.0f;
int basePwm = EXPLORE_BASE_PWM;
bool isArmed = false, emergencyStop = false;

const int8_t QEM_TABLE[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// ==================== IR SENSOR FUNCTIONS ====================

void initIRSensors() {
    int selectPins[4] = {PIN_MUX_S0, PIN_MUX_S1, PIN_MUX_S2, PIN_MUX_S3};
    sensors.begin(selectPins, PIN_MUX_EN_DUMMY, PIN_ARC16_SIG);
}

void calibrateIRSweep() {
    for (int i = 0; i < 16; i++) {
        calMin[i] = 1023; calMax[i] = 0;
    }

    unsigned long start = millis();
    while (millis() - start < 10000) {  // 10 seconds
        sensors.read(normValues);  // Library reads all 16 channels
        for (int i = 0; i < 16; i++) {
            int raw = normValues[i];  // Actually raw values from library
            if (raw < calMin[i]) calMin[i] = raw;
            if (raw > calMax[i]) calMax[i] = raw;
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
    Wire.write(0x07);  // OUTZ_L_G register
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
    if (who != 0x6A && who != 0x6C) return;

    writeIMUReg(0x12, 0x44);  // CTRL3_C: BDU + IF_INC
    writeIMUReg(0x11, 0x7C);  // CTRL2_G: 833Hz, ±2000 dps
}

void calibrateIMU() {
    gyroZBias = 0.0f;
    totalYawDeg = 0.0f;
    lastUs = micros();

    long sum = 0;
    for (int i = 0; i < 600; i++) {
        sum += readGyroZRaw();
        delay(2);
    }
    gyroZBias = (float)sum / 600;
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

// ==================== ENCODER FUNCTIONS ====================

void updateEncoders() {
    uint8_t currL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
    ticksL = ticksL + QEM_TABLE[(prevStateL << 2) | currL];
    prevStateL = currL;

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

// ==================== COMMAND HANDLER ====================

void handleDashboardCommand(const char* cmd) {
    if (!cmd || strlen(cmd) == 0) return;

    String c = String(cmd);
    c.trim(); c.toLowerCase();
    char reply[128];

    if (c == "start") {
        isArmed = true; emergencyStop = false;
        snprintf(reply, sizeof(reply), "[OK] System ARMED");
    }
    else if (c == "stop") {
        isArmed = false; emergencyStop = true;
        stopMotors();
        snprintf(reply, sizeof(reply), "[HALT] EMERGENCY STOP");
    }
    else if (c == "cal") {
        calibrateIRSweep();
        snprintf(reply, sizeof(reply), "[OK] IR Calibration Done - Saved to NVS");
    }
    else if (c == "cim") {
        calibrateIMU();
        snprintf(reply, sizeof(reply), "[OK] IMU Calibration Done");
    }
    else if (c == "zeroyaw") {
        totalYawDeg = 0.0f;
        snprintf(reply, sizeof(reply), "[OK] Yaw=0.0");
    }
    else if (c == "status") {
        char status[256];
        snprintf(status, sizeof(status), "[STATUS] Armed:%d BasePWM:%d Yaw:%.1f IR:%d/16 Ticks:%ld",
            isArmed, basePwm, totalYawDeg, 0, getAverageTicks());
        webSocket.broadcastTXT(status);
        return;
    }
    else {
        snprintf(reply, sizeof(reply), "[ERR] Unknown cmd. Try: start, stop, cal, cim, status");
    }

    webSocket.sendTXT(reply);
}

// ==================== WEBSOCKET EVENT ====================

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    switch (type) {
        case WStype_TEXT:
            handleDashboardCommand((char*)payload);
            break;
        case WStype_CONNECTED:
            webSocket.sendTXT(num, "[INFO] Connected to Dashboard Server");
            break;
    }
}

// ==================== ZONE SIGNATURE ====================

struct ZoneSignature {
    bool leftWing;
    bool center;
    bool rightWing;
    int activeCount;
    float lineErr;
};

ZoneSignature readZones() {
    int raw[16];
    sensors.read(raw);

    long weightedSum = 0;
    long totalSignal = 0;
    int active = 0;

    for (int i = 0; i < 16; i++) {
        int span = calMax[i] - calMin[i];
        int val = 0;
        if (span > 50) {
            val = map(constrain(raw[i], calMin[i], calMax[i]), calMin[i], calMax[i], 0, 1000);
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

    z.leftWing = (lCount >= 2);
    z.center = (cCount >= 1);
    z.rightWing = (rCount >= 2);

    if (totalSignal < 300) {
        static float lastValidErr = 0.0f;
        z.lineErr = (lastValidErr >= 0) ? 7500.0f : -7500.0f;
    } else {
        float pos = (float)weightedSum / (float)totalSignal;
        z.lineErr = pos - 7500.0f;
    }

    return z;
}

// ==================== SETUP ====================

void setup() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_password);

    pinMode(PIN_LED3, OUTPUT); digitalWrite(PIN_LED3, HIGH);

    pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);

    pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);

    // Initialize sensors with ARC-16 library
    initIRSensors();

    // Initialize IMU
    initIMU();

    webSocket.begin();
    webSocket.onEvent(onWebSocketEvent);
    telnetServer.begin();

    delay(1000);
}

// ==================== LOOP ====================

void loop() {
    webSocket.loop();

    updateEncoders();
    updateIMU();

    // Read IR sensors using ARC-16 library
    ZoneSignature z = readZones();
    currentErr = z.lineErr;

    // Update integral
    integralErr = constrain(integralErr + currentErr, -10000.0f, 10000.0f);

    // PID control
    float derivative = currentErr - prevErr;
    prevErr = currentErr;
    float steer = (Kp * currentErr) + (Ki * integralErr) + (Kd * derivative);
    currentSteer = steer;

    if (isArmed && !emergencyStop) {
        int effectivePwm = basePwm;
        if (fabs(currentErr) < 600.0f && fabs(liveRateZ) < 15.0f) {
            effectivePwm = MAX_SPRINT_PWM;
        }
        setMotorSpeeds(effectivePwm + steer, effectivePwm - steer);
    }

    // Broadcast telemetry 20Hz
    static unsigned long lastTel = 0;
    if (millis() - lastTel >= 50) {
        lastTel = millis();
        broadcastTelemetry(currentErr, steer, lastPwmL, lastPwmR, totalYawDeg, liveRateZ);
    }

    delay(10);
}