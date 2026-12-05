#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ARC16.h>
#include "Config.h"

// ==================== RUNTIME TUNABLE PARAMETERS ====================
float Kp          = DEFAULT_KP;
float Ki          = DEFAULT_KI;
float Kd          = DEFAULT_KD;
int   basePwm     = DEFAULT_BASE_PWM;
bool  botRunning  = false;
int   steerSign   = 1;      // +1 or -1 (toggled by INVERT STEER button)
bool  isCalibrated = false;

// ==================== ARC-16 SENSOR OBJECT ====================
ARC16 sensors;
int selectPins[4] = {PIN_MUX_S0, PIN_MUX_S1, PIN_MUX_S2, PIN_MUX_S3};
int rawValues[16];

// ==================== LSM6DSO IMU STATE (I2C 0x6B) ====================
bool  imuReady   = false;
float gyroZBias  = 0.0f;
float yawDeg     = 0.0f;
unsigned long lastImuUs = 0;

// ==================== PID & MOTOR TELEMETRY ====================
float integralErr = 0.0f;
float prevErr     = 0.0f;
float steerOut    = 0.0f;
int   lastPwmL    = 0;
int   lastPwmR    = 0;

// ==================== UDP TELEMETRY & CLI SERVER ====================
WiFiUDP udp;
const uint16_t CMD_LISTEN_PORT = 8080;
const uint16_t BRIDGE_PORT     = 9000;
IPAddress      broadcastIP(192, 168, 4, 255);

void sendLog(const char* msg) {
    Serial.print(msg);
    udp.beginPacket(broadcastIP, BRIDGE_PORT);
    udp.write((uint8_t*)msg, strlen(msg));
    udp.endPacket();
}

// ==================== TB6612FNG MOTOR CONTROL (20 kHz) ====================
void initMotors() {
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT);
    pinMode(PIN_BIN2, OUTPUT);

    ledcAttach(PIN_PWMA, 20000, 8);
    ledcAttach(PIN_PWMB, 20000, 8);

    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, HIGH);
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, HIGH);
    ledcWrite(PIN_PWMA, 0);
    ledcWrite(PIN_PWMB, 0);
}

void setMotors(int leftSpeed, int rightSpeed) {
    leftSpeed  = constrain(leftSpeed,  -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);
    lastPwmL   = leftSpeed;
    lastPwmR   = rightSpeed;

    // Channel A (Left Motor)
    if (leftSpeed > 0) {
        digitalWrite(PIN_AIN1, HIGH);
        digitalWrite(PIN_AIN2, LOW);
        ledcWrite(PIN_PWMA, leftSpeed);
    } else if (leftSpeed < 0) {
        digitalWrite(PIN_AIN1, LOW);
        digitalWrite(PIN_AIN2, HIGH);
        ledcWrite(PIN_PWMA, -leftSpeed);
    } else {
        digitalWrite(PIN_AIN1, HIGH);
        digitalWrite(PIN_AIN2, HIGH);
        ledcWrite(PIN_PWMA, 0);
    }

    // Channel B (Right Motor)
    if (rightSpeed > 0) {
        digitalWrite(PIN_BIN1, HIGH);
        digitalWrite(PIN_BIN2, LOW);
        ledcWrite(PIN_PWMB, rightSpeed);
    } else if (rightSpeed < 0) {
        digitalWrite(PIN_BIN1, LOW);
        digitalWrite(PIN_BIN2, HIGH);
        ledcWrite(PIN_PWMB, -rightSpeed);
    } else {
        digitalWrite(PIN_BIN1, HIGH);
        digitalWrite(PIN_BIN2, HIGH);
        ledcWrite(PIN_PWMB, 0);
    }
}

// ==================== LSM6DSO IMU DRIVER (0x6B) ====================
void writeImuReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(IMU_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

int16_t readGyroZRaw() {
    Wire.beginTransmission(IMU_I2C_ADDR);
    Wire.write(0x26); // OUTZ_L_G
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)IMU_I2C_ADDR, (uint8_t)2);
    if (Wire.available() < 2) return 0;
    uint8_t lo = Wire.read();
    uint8_t hi = Wire.read();
    return (int16_t)((hi << 8) | lo);
}

void initIMU() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    Wire.beginTransmission(IMU_I2C_ADDR);
    Wire.write(0x0F); // WHO_AM_I
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)IMU_I2C_ADDR, (uint8_t)1);

    if (Wire.available() && Wire.read() == 0x6C) {
        writeImuReg(0x11, 0x6C); // CTRL2_G: 416 Hz ODR, ±2000 dps (70 mdps/LSB)
        writeImuReg(0x12, 0x44); // CTRL3_C: BDU = 1, IF_INC = 1
        delay(50);

        // 0.5s stationary gyro bias calibration
        long sum = 0;
        for (int i = 0; i < 200; i++) {
            sum += readGyroZRaw();
            delay(2);
        }
        gyroZBias = (float)sum / 200.0f;
        yawDeg    = 0.0f;
        lastImuUs = micros();
        imuReady  = true;
        Serial.printf("[IMU] LSM6DSO Ready @ 0x6B | GyroZ Bias: %.2f\n", gyroZBias);
    } else {
        imuReady = false;
        Serial.println("[WARN] LSM6DSO not detected on I2C (0x6B). Continuing without IMU.");
    }
}

void updateIMU() {
    if (!imuReady) return;
    unsigned long nowUs = micros();
    float dt = (nowUs - lastImuUs) * 1e-6f;
    lastImuUs = nowUs;
    if (dt <= 0.0f || dt > 0.1f) return;

    float rawZ = (float)readGyroZRaw() - gyroZBias;
    if (fabs(rawZ) < 3.0f) rawZ = 0.0f; // Deadband against micro-drift
    float dps = rawZ * 0.070f;          // 70 mdps/LSB @ ±2000 dps
    yawDeg += dps * dt;
}

// ==================== 4-SECOND ARC-16 CALIBRATION ====================
void runCalibration() {
    botRunning = false;
    setMotors(0, 0);
    sendLog("[CAL] Sweep ARC-16 over WHITE line & BLACK floor for 4 seconds...\n");

    unsigned long startMs = millis();
    while (millis() - startMs < 4000) {
        sensors.calibrate();
        digitalWrite(PIN_LED3, (millis() / 100) % 2);
        delay(5);
    }
    digitalWrite(PIN_LED3, LOW);
    isCalibrated = true;
    integralErr  = 0.0f;
    prevErr      = 0.0f;
    sendLog("[CAL] Calibration DONE! Ready to START.\n");
}

// ==================== COMMAND PARSER ====================
void executeCommand(String cmd) {
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0) return;

    char reply[140];
    if (cmd.startsWith("set kp ")) {
        Kp = cmd.substring(7).toFloat();
        snprintf(reply, sizeof(reply), "[OK] Kp -> %.5f\n", Kp);
    }
    else if (cmd.startsWith("set ki ")) {
        Ki = cmd.substring(7).toFloat();
        integralErr = 0.0f;
        snprintf(reply, sizeof(reply), "[OK] Ki -> %.5f\n", Ki);
    }
    else if (cmd.startsWith("set kd ")) {
        Kd = cmd.substring(7).toFloat();
        snprintf(reply, sizeof(reply), "[OK] Kd -> %.5f\n", Kd);
    }
    else if (cmd.startsWith("set base ")) {
        basePwm = constrain(cmd.substring(9).toInt(), 0, 255);
        snprintf(reply, sizeof(reply), "[OK] Base PWM -> %d\n", basePwm);
    }
    else if (cmd == "cal") {
        runCalibration();
        return;
    }
    else if (cmd == "invert") {
        steerSign = -steerSign;
        snprintf(reply, sizeof(reply), "[OK] Steer Polarity -> %s\n", (steerSign > 0) ? "NORMAL (+1)" : "INVERTED (-1)");
    }
    else if (cmd == "zero_yaw") {
        yawDeg = 0.0f;
        snprintf(reply, sizeof(reply), "[OK] IMU Yaw Reset -> 0.0 deg\n");
    }
    else if (cmd == "start") {
        botRunning  = true;
        integralErr = 0.0f;
        prevErr     = 0.0f;
        digitalWrite(PIN_LED3, HIGH);
        snprintf(reply, sizeof(reply), "[RUN] Bot ARMED / Motors Active!\n");
    }
    else if (cmd == "stop") {
        botRunning = false;
        setMotors(0, 0);
        digitalWrite(PIN_LED3, LOW);
        snprintf(reply, sizeof(reply), "[HALT] EMERGENCY STOP!\n");
    }
    else if (cmd == "status") {
        snprintf(reply, sizeof(reply), "[STATUS] %s | Cal:%s | Kp:%.4f Ki:%.4f Kd:%.4f Base:%d | Yaw:%.1f\n",
                 botRunning ? "RUN" : "STOP", isCalibrated ? "YES" : "NO", Kp, Ki, Kd, basePwm, yawDeg);
    }
    else {
        snprintf(reply, sizeof(reply), "[ERR] Cmds: start, stop, cal, invert, zero_yaw, status, set kp/ki/kd/base <v>\n");
    }

    sendLog(reply);
}

void handleIncomingCommands() {
    int pktSize = udp.parsePacket();
    if (pktSize > 0) {
        char incoming[128];
        int len = udp.read(incoming, sizeof(incoming) - 1);
        if (len > 0) {
            incoming[len] = '\0';
            executeCommand(String(incoming));
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);

    pinMode(PIN_LED3, OUTPUT);
    pinMode(PIN_KEY3, INPUT_PULLUP);
    digitalWrite(PIN_LED3, LOW);

    initMotors();
    initIMU();

    // Initialize ARC-16 on ADC1_CH5 (GPIO 33 - Wi-Fi Safe!)
    analogReadResolution(10);
    analogSetPinAttenuation(PIN_ARC16_SIG, ADC_11db);
    sensors.begin(selectPins, PIN_MUX_EN_DUMMY, PIN_ARC16_SIG);
    sensors.setLine(WHITE);
    sensors.setThreshold(500);

    // Start ESP32 SoftAP & UDP Listener
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
    udp.begin(CMD_LISTEN_PORT);

    Serial.printf("\n[COCKPIT FIRMWARE] SoftAP '%s' Ready | IP: %s\n",
                  WIFI_AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop() {
    // 1. Wireless commands & IMU integration
    handleIncomingCommands();
    updateIMU();

    // 2. Scan ARC-16 array
    sensors.read(rawValues);
    int lineErr = sensors.getError();

    // 3. Physical KEY3 emergency toggle
    if (digitalRead(PIN_KEY3) == LOW) {
        botRunning = !botRunning;
        if (!botRunning) setMotors(0, 0);
        digitalWrite(PIN_LED3, botRunning ? HIGH : LOW);
        char msg[64];
        snprintf(msg, sizeof(msg), "[KEY3] State -> %s\n", botRunning ? "RUN" : "STOP");
        sendLog(msg);
        delay(250);
    }

    // 4. Closed-Loop PID Motor Drive (100 Hz control loop)
    static unsigned long lastPidMs = 0;
    unsigned long nowMs = millis();
    if (nowMs - lastPidMs >= 10) {
        lastPidMs = nowMs;

        if (botRunning) {
            float err = (float)lineErr;
            integralErr = constrain(integralErr + err, -5000.0f, 5000.0f);
            float deriv = err - prevErr;
            prevErr = err;

            steerOut = steerSign * (Kp * err + Ki * integralErr + Kd * deriv);
            int pwmL = constrain((int)(basePwm + steerOut), -255, 255);
            int pwmR = constrain((int)(basePwm - steerOut), -255, 255);
            setMotors(pwmL, pwmR);
        } else {
            steerOut = 0.0f;
            setMotors(0, 0);
        }
    }

    // 5. Stream All Telemetry Variables at 20 Hz
    static unsigned long lastGraphMs = 0;
    if (nowMs - lastGraphMs >= 50) {
        lastGraphMs = nowMs;

        char pktA[180];
        int posA = 0;
        for (int i = 0; i < 8; i++) {
            posA += snprintf(pktA + posA, sizeof(pktA) - posA, ">ch%d:%d\n", i, rawValues[i]);
        }
        udp.beginPacket(broadcastIP, BRIDGE_PORT);
        udp.write((uint8_t*)pktA, posA);
        udp.endPacket();

        char pktB[250];
        int posB = 0;
        for (int i = 8; i < 16; i++) {
            posB += snprintf(pktB + posB, sizeof(pktB) - posB, ">ch%d:%d\n", i, rawValues[i]);
        }
        posB += snprintf(pktB + posB, sizeof(pktB) - posB,
                         ">err:%d\n>steer:%.1f\n>pwmL:%d\n>pwmR:%d\n>yaw:%.1f\n",
                         lineErr, steerOut, lastPwmL, lastPwmR, yawDeg);
        udp.beginPacket(broadcastIP, BRIDGE_PORT);
        udp.write((uint8_t*)pktB, posB);
        udp.endPacket();
    }
}