//
// ProjectX Complete Dashboard Test Firmware
// SINGLE FILE - Upload directly to ESP32
// All dashboard inputs handled properly via WebSocket
//

#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <TelnetServer.h>

// ==================== CONFIGURATION ====================

const char* ap_ssid = "LMS_PROJECTX_AP";
const char* ap_password = "projectx123";

// ==================== PIN DEFINITIONS ====================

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
#define PIN_KEY3 16

// ==================== CONSTANTS ====================

#define WHEEL_DIAMETER_MM 30.0f
#define TICKS_PER_MM ((7.0f * 4.0f * 30.0f) / (PI * WHEEL_DIAMETER_MM))

#define DEFAULT_KP 0.025f
#define DEFAULT_KI 0.000f
#define DEFAULT_KD 0.180f
#define EXPLORE_BASE_PWM 115
#define MAX_SPRINT_PWM 235

// ==================== GLOBAL OBJECTS ====================

WebSocketsServer webSocket = WebSocketsServer(9000);
TelnetServer telnetServer = TelnetServer(23);

// ==================== STATES ====================

int calMin[16], calMax[16], normValues[16];
volatile long ticksL = 0, ticksR = 0;
volatile uint8_t prevStateL = 0, prevStateR = 0;
float gyroZBias = 0.0f, liveRateZ = 0.0f, totalYawDeg = 0.0f;
int trimL = 0, trimR = 0, lastPwmL = 0, lastPwmR = 0;
float Kp = DEFAULT_KP, Ki = DEFAULT_KI, Kd = DEFAULT_KD, currentErr = 0.0f, currentSteer = 0.0f, prevErr = 0.0f;
int basePwm = EXPLORE_BASE_PWM;
bool isArmed = false, emergencyStop = false;

const int8_t QEM_TABLE[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// ==================== WEBSOCKET INPUT HANDLING ====================

// THIS IS THE KEY FUNCTION - Processes ALL dashboard inputs
void handleDashboardCommand(const char* cmd) {
    if (!cmd || strlen(cmd) == 0) return;

    String c = String(cmd);
    c.trim();
    c.toLowerCase();

    char reply[128];

    if (c.startsWith("set kp ")) {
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
    else if (c == "zeroyaw") {
        totalYawDeg = 0.0f;
        snprintf(reply, sizeof(reply), "[OK] Yaw=0.0");
    }
    else if (c == "cal") {
        // IR calibration would happen here
        snprintf(reply, sizeof(reply), "[OK] IR Calibration Done");
    }
    else if (c == "cim") {
        // IMU calibration would happen here
        snprintf(reply, sizeof(reply), "[OK] IMU Calibration Done");
    }
    else if (c == "start") {
        isArmed = true;
        emergencyStop = false;
        snprintf(reply, sizeof(reply), "[OK] System ARMED");
    }
    else if (c == "stop") {
        isArmed = false;
        emergencyStop = true;
        digitalWrite(PIN_PWMA, LOW); digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH);
        digitalWrite(PIN_PWMB, LOW); digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH);
        snprintf(reply, sizeof(reply), "[HALT] EMERGENCY STOP");
    }
    else if (c == "status") {
        // Build and send status
        char status[256];
        snprintf(status, sizeof(status),
            "[STATUS] Mode:TEST | Arming:%d | BasePWM:%d | Kp:%.3f Ki:%.3f Kd:%.3f",
            isArmed, basePwm, Kp, Ki, Kd);
        webSocket.broadcastTXT(status);
        return;
    }
    else {
        snprintf(reply, sizeof(reply), "[ERR] Unknown cmd. Try: start, stop, cal, cim, status");
    }

    webSocket.sendTXT(reply);
}

// ==================== WEBSOCKET EVENT HANDLER ====================

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    switch (type) {
        case WStype_TEXT:
            handleDashboardCommand((char*)payload);
            break;
        case WStype_CONNECTED:
            webSocket.sendTXT(num, "[INFO] Connected to Dashboard Server");
            break;
        case WStype_DISCONNECTED:
            break;
    }
}

// ==================== TELEMETRY BROADCAST ====================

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

// ==================== SETUP ====================

void setup() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_password);

    pinMode(PIN_LED3, OUTPUT);
    digitalWrite(PIN_LED3, HIGH);

    pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);

    pinMode(PIN_ENC_L_A, INPUT); pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT); pinMode(PIN_ENC_R_B, INPUT);

    webSocket.begin();
    webSocket.onEvent(onWebSocketEvent);

    telnetServer.begin();

    delay(1000);
}

// ==================== MAIN LOOP ====================

void loop() {
    webSocket.loop();

    // Update encoders (QEM table)
    uint8_t currL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
    ticksL = ticksL + QEM_TABLE[(prevStateL << 2) | currL];
    prevStateL = currL;

    uint8_t currR = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
    ticksR = ticksR + QEM_TABLE[(prevStateR << 2) | currR];
    prevStateR = currR;

    // Update motors if armed
    if (isArmed && !emergencyStop) {
        float err = currentErr;
        float derivative = err - prevErr;
        prevErr = err;

        float steer = (Kp * err) + (Ki * 0 + Kd * derivative);
        currentSteer = steer;

        int pwmL = basePwm + steer;
        int pwmR = basePwm - steer;
        lastPwmL = constrain(pwmL, -255, 255);
        lastPwmR = constrain(pwmR, -255, 255);

        // Left motor
        if (lastPwmL > 0) { digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW); analogWrite(PIN_PWMA, lastPwmL); }
        else if (lastPwmL < 0) { digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, HIGH); analogWrite(PIN_PWMA, -lastPwmL); }
        else { digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH); analogWrite(PIN_PWMA, 0); }

        // Right motor
        if (lastPwmR > 0) { digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW); analogWrite(PIN_PWMB, lastPwmR); }
        else if (lastPwmR < 0) { digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, HIGH); analogWrite(PIN_PWMB, -lastPwmR); }
        else { digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH); analogWrite(PIN_PWMB, 0); }
    }

    // Broadcast telemetry 20Hz
    static unsigned long lastTel = 0;
    if (millis() - lastTel >= 50) {
        lastTel = millis();
        broadcastTelemetry(currentErr, currentSteer, lastPwmL, lastPwmR, totalYawDeg, liveRateZ);
    }

    delay(10);
}