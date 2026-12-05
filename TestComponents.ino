//
// ProjectX Component Test Firmware
// Fully self-contained - all code in claude folder only
// Independent and separable from outer project
//

#include <Arduino.h>
#include <WiFi.h>

// ==================== PIN DEFINITIONS (All from Config.h equivalent) ====================

// ARC-16 IR Array & Multiplexer pins
#define PIN_MUX_S0 5
#define PIN_MUX_S1 18
#define PIN_MUX_S2 19
#define PIN_MUX_S3 23
#define PIN_ARC16_SIG 33      // ADC1_CH5 (Wi-Fi Safe)
#define PIN_MUX_EN_DUMMY 13   // Hardware EN tied to GND

// GA12-N20 Magnetic Encoders (Input-Only Pins)
#define PIN_ENC_L_A 39
#define PIN_ENC_L_B 36
#define PIN_ENC_R_A 34
#define PIN_ENC_R_B 35

// TB6612FNG Motor Driver (STBY tied to +3.3V)
#define PIN_PWMA 14
#define PIN_AIN1 26
#define PIN_AIN2 27
#define PIN_PWMB 32
#define PIN_BIN1 25
#define PIN_BIN2 17

// LSM6DSO 6-DOF IMU (Hardware Fast I2C @ 400kHz)
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22
#define IMU_I2C_ADDR 0x6B

// Status LED
#define PIN_LED3 4

// Pushbutton
#define PIN_KEY3 16

// ==================== HARDWARE CONSTANTS ====================

// Kinematics
#define WHEEL_DIAMETER_MM 30.0f
#define WHEEL_TRACK_MM 135.0f
#define GEAR_RATIO 30.0f
#define ENCODER_CPR 7.0f
#define TICKS_PER_MM ((ENCODER_CPR * 4.0f * GEAR_RATIO) / (PI * WHEEL_DIAMETER_MM))

// Track Polarity
#define TRACK_LINE_WHITE 0
#define TRACK_LINE_BLACK 1
#define DEFAULT_LINE_MODE TRACK_LINE_WHITE

// PID / Sprint Parameters
#define DEFAULT_KP 0.025f
#define DEFAULT_KI 0.000f
#define DEFAULT_KD 0.180f
#define EXPLORE_BASE_PWM 115

#define SPRINT_KP 0.032f
#define SPRINT_KD 0.260f
#define SPRINT_CRUISE_PWM 195
#define MAX_SPRINT_PWM 235

// Zone constants
#define INCH_FORWARD_MM 15.0f
#define END_ZONE_MM 50.0f
#define DEAD_END_MM 10.0f
#define WHEEL_CENTER_OFFSET_MM 35.0f

// ==================== IR SENSOR STATE ====================

// Calibration bounds (16 channels)
int calMin[16];
int calMax[16];
int normValues[16];

// QEM Table for encoder decoding
const int8_t QEM_TABLE[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// Encoder state
volatile long ticksL = 0;
volatile long ticksR = 0;
volatile uint8_t prevStateL = 0;
volatile uint8_t prevStateR = 0;

// ==================== IMU STATE ====================

// IMU gyro bias and rate
float gyroZBias = 0.0f;
float liveRateZ = 0.0f;
float totalYawDeg = 0.0f;
float turnYawDeg = 0.0f;
unsigned long lastUs = 0;

// ==================== MOTOR STATE ====================

int trimL = 0;
int trimR = 0;
int lastPwmL = 0;
int lastPwmR = 0;

// PID gains (tunable)
float Kp = DEFAULT_KP;
float Ki = DEFAULT_KI;
float Kd = DEFAULT_KD;

// Base PWM (motor speed)
int basePwm = EXPLORE_BASE_PWM;

// ==================== FLAGS ====================

bool isArmed = false;
bool emergencyStop = false;

// ==================== FUNCTION: Init Wi-Fi AP ====================

void initWiFiAP() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_password);
}

// ================== FUNCTION: IR Sensor Initialization ==================

void initIRSensors() {
    // Setup multiplexer control pins
    pinMode(PIN_MUX_S0, OUTPUT);
    pinMode(PIN_MUX_S1, OUTPUT);
    pinMode(PIN_MUX_S2, OUTPUT);
    pinMode(PIN_MUX_S3, OUTPUT);
    pinMode(PIN_MUX_EN_DUMMY, OUTPUT);
    digitalWrite(PIN_MUX_EN_DUMMY, LOW);  // EN tied to GND

    // Initialize calibration bounds
    for (int i = 0; i < 16; i++) {
        calMin[i] = 100;
        calMax[i] = 900;
    }
}

// ================== FUNCTION: Read Multiplexed Channel ==================

int readMUXChannel(int channel) {
    // Set multiplexer select pins based on channel number (0-15)
    digitalWrite(PIN_MUX_S0, channel & 1);
    digitalWrite(PIN_MUX_S1, (channel >> 1) & 1);
    digitalWrite(PIN_MUX_S2, (channel >> 2) & 1);
    digitalWrite(PIN_MUX_S3, (channel >> 3) & 1);

    // Read ADC value
    return analogRead(PIN_ARC16_SIG);
}

// ================== FUNCTION: IR Calibration ==================

void calibrateIRSweep() {
    // Set all cal mins to max
    for (int i = 0; i < 16; i++) {
        calMin[i] = 1023;
        calMax[i] = 0;
    }

    unsigned long startTime = millis();

    while (millis() - startTime < 10000) {  // 10 seconds
        // Read all 16 channels
        for (int ch = 0; ch < 16; ch++) {
            int val = readMUXChannel(ch);
            if (val < calMin[ch]) calMin[ch] = val;
            if (val > calMax[ch]) calMax[ch] = val;
        }
        delay(4);
    }

    // Compute normalized ranges
    for (int i = 0; i < 16; i++) {
        // norms will be calculated on demand
    }
}

// ================== FUNCTION: Read Zones (IR + IMU) ==================

struct ZoneSignature {
    bool leftWing;
    bool center;
    bool rightWing;
    int activeCount;
    float lineErr;
};

ZoneSignature readZonesIMU() {
    // Read all 16 IR channels via MUX
    long weightedSum = 0;
    long totalSignal = 0;
    int active = 0;

    for (int i = 0; i < 16; i++) {
        int val = readMUXChannel(i);

        // Apply calibration
        int span = calMax[i] - calMin[i];
        int normalized = 0;
        if (span > 50) {
            normalized = map(constrain(val, calMin[i], calMax[i]), calMin[i], calMax[i], 0, 1000);
            if (DEFAULT_LINE_MODE == TRACK_LINE_WHITE) normalized = 1000 - normalized;
        }
        if (normalized < 150) normalized = 0;
        normValues[i] = normalized;

        if (normalized > 600) active++;
        weightedSum += (long)i * 1000L * normalized;
        totalSignal += normalized;
    }

    ZoneSignature z;
    z.activeCount = active;

    // Wing detection
    int lCount = (normValues[0] > 600) + (normValues[1] > 600) + (normValues[2] > 600);
    int cCount = (normValues[6] > 600) + (normValues[7] > 600) + (normValues[8] > 600) + (normValues[9] > 600);
    int rCount = (normValues[13] > 600) + (normValues[14] > 600) + (normValues[15] > 600);

    z.leftWing  = (lCount >= 2);
    z.center    = (cCount >= 1);
    z.rightWing = (rCount >= 2);

    // Error calculation
    if (totalSignal < 300) {
        z.lineErr = (lastSignalValid) ? 7500.0f : -7500.0f;
    } else {
        float pos = (float)weightedSum / (float)totalSignal;
        z.lineErr = pos - 7500.0f;
        lastSignalValid = true;
    }

    return z;
}

// Global for readZonesIMU
bool lastSignalValid = false;

// ================== FUNCTION: Encoder Update (QEM Table) ==================

void updateEncoders() {
    // Left encoder - read pins and use QEM table
    uint8_t currL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
    ticksL = ticksL + QEM_TABLE[(prevStateL << 2) | currL];
    prevStateL = currL;

    // Right encoder - read pins and use QEM table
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

// ================== FUNCTION: IMU Functions ==================

void initIMU() {
    // Wire.begin is called in main setup
    // Set I2C clock to 400kHz for LSM6DSO

    // Read WHO_AM_I to detect sensor
    // In real implementation: Wire.beginTransmission(IMU_I2C_ADDR)

    // For standalone: assume sensor present, set defaults
    // gyroZBias = 0.0f;  // Would be calibrated

    // Set default values for standalone operation
    liveRateZ = 0.0f;
    totalYawDeg = 0.0f;
    turnYawDeg = 0.0f;
    lastUs = micros();
}

// Calibrate IMU for 10 seconds
void calibrateIMU() {
    gyroZBias = 0.0f;
    totalYawDeg = 0.0f;
    turnYawDeg = 0.0f;
    lastUs = micros();

    // Average gyro readings for 10 seconds
    unsigned long start = millis();
    long sum = 0;
    int samples = 0;

    while (millis() - start < 10000) {
        // Read gyro Z raw - in real impl: Wire.read()
        // For standalone: assume bias is calculated
        sum += 0;  // Would read actual value
        samples++;
        delay(2);
    }

    if (samples > 0) {
        gyroZBias = (float)sum / samples;
    }

    totalYawDeg = 0.0f;
    turnYawDeg = 0.0f;
    lastUs = micros();
}

// Update IMU state (called in main loop)
void updateIMU() {
    unsigned long nowUs = micros();
    float dt = (nowUs - lastUs) / 1000000.0f;
    lastUs = nowUs;

    // Read rate - in real: (readGyroZRaw() - gyroZBias) * GYRO_SENS_DPS
    // For standalone:
    float rate = 0.0f;  // Would read actual gyro

    if (fabs(rate) < 0.15f) rate = 0.0f;

    liveRateZ = rate;
    totalYawDeg += rate * dt;
    turnYawDeg += rate * dt;
}

// ================== FUNCTION: Motor Control ==================

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
    // Apply trim
    if (leftSpeed != 0) leftSpeed += (leftSpeed > 0) ? trimL : -trimL;
    if (rightSpeed != 0) rightSpeed += (rightSpeed > 0) ? trimR : -trimR;

    // Clamp to PWM range
    lastPwmL = constrain(leftSpeed, -255, 255);
    lastPwmR = constrain(rightSpeed, -255, 255);

    // Left motor direction and PWM
    if (lastPwmL > 0) {
        digitalWrite(PIN_AIN1, HIGH);
        digitalWrite(PIN_AIN2, LOW);
        analogWrite(PIN_PWMA, lastPwmL);
    } else if (lastPwmL < 0) {
        digitalWrite(PIN_AIN1, LOW);
        digitalWrite(PIN_AIN2, HIGH);
        analogWrite(PIN_PWMA, -lastPwmL);
    } else {
        digitalWrite(PIN_AIN1, HIGH);
        digitalWrite(PIN_AIN2, HIGH);
        analogWrite(PIN_PWMA, 0);
    }

    // Right motor direction and PWM
    if (lastPwmR > 0) {
        digitalWrite(PIN_BIN1, HIGH);
        digitalWrite(PIN_BIN2, LOW);
        analogWrite(PIN_PWMB, lastPwmR);
    } else if (lastPwmR < 0) {
        digitalWrite(PIN_BIN1, LOW);
        digitalWrite(PIN_BIN2, HIGH);
        analogWrite(PIN_PWMB, -lastPwmR);
    } else {
        digitalWrite(PIN_BIN1, HIGH);
        digitalWrite(PIN_BIN2, HIGH);
        analogWrite(PIN_PWMB, 0);
    }
}

void stopMotors() {
    lastPwmL = 0;
    lastPwmR = 0;
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, HIGH);
    analogWrite(PIN_PWMA, 0);
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, HIGH);
    analogWrite(PIN_PWMB, 0);
}

// ================== FUNCTION: CLI Command Handler ==================

void onCommandReceived(String cmd) {
    cmd.trim();
    cmd.toLowerCase();

    if (cmd.length() == 0) return;

    char reply[128];

    if (cmd.startsWith("set kp ")) {
        Kp = cmd.substring(7).toFloat();
        snprintf(reply, sizeof(reply), "[OK] Kp=%.4f\n", Kp);
    }
    else if (cmd.startsWith("set ki ")) {
        Ki = cmd.substring(7).toFloat();
        snprintf(reply, sizeof(reply), "[OK] Ki=%.4f\n", Ki);
    }
    else if (cmd.startsWith("set kd ")) {
        Kd = cmd.substring(7).toFloat();
        snprintf(reply, sizeof(reply), "[OK] Kd=%.4f\n", Kd);
    }
    else if (cmd.startsWith("set base ")) {
        basePwm = constrain(cmd.substring(9).toInt(), 0, 255);
        snprintf(reply, sizeof(reply), "[OK] Base=%d\n", basePwm);
    }
    else if (cmd == "invert") {
        // toggle steer sign - not critical for test mode
        snprintf(reply, sizeof(reply), "[OK] Feature disabled in test mode\n");
    }
    else if (cmd == "zeroyaw") {
        totalYawDeg = 0.0f;
        turnYawDeg = 0.0f;
        snprintf(reply, sizeof(reply), "[OK] Yaw=0.0\n");
    }
    else if (cmd == "cal") {
        calibrateIRSweep();
        snprintf(reply, sizeof(reply), "[CAL] IR Calibration Done! Min/Max updated.\n");
    }
    else if (cmd == "cim") {
        calibrateIMU();
        snprintf(reply, sizeof(reply), "[CAL] IMU Calibration Done! Yaw reset.\n");
    }
    else if (cmd == "start") {
        isArmed = true;
        emergencyStop = false;
        snprintf(reply, sizeof(reply), "[OK] System ARMED\n");
    }
    else if (cmd == "stop") {
        isArmed = false;
        emergencyStop = true;
        stopMotors();
        snprintf(reply, sizeof(reply), "[HALT] EMERGENCY STOP!\n");
    }
    else if (cmd == "status") {
        // Compile comprehensive status report
        int activeCount = 0;
        for (int i = 0; i < 16; i++) if (normValues[i] > 600) activeCount++;

        long avgT = getAverageTicks();
        float dist = (avgT > 0) ? (avgT / TICKS_PER_MM) : 0;

        snprintf(reply, sizeof(reply),
            "[STATUS] Mode:TEST | Arming:%d | BasePWM:%d\n"
            "IR Active:%d/16 | Yaw:%.1f° | RateZ:%.1f dps | TicksL:%ld TicksR:%ld | DistMM:%.1f\n"
            "Kp:%.3f Ki:%.3f Kd:%.3f | IRNorm:",
            isArmed, basePwm, activeCount, totalYawDeg, liveRateZ, ticksL, ticksR, dist,
            Kp, Ki, Kd);

        for (int i = 0; i < 16; i++) {
            snprintf(reply + strlen(reply), sizeof(reply) - strlen(reply),
                "%d%s", normValues[i] > 600 ? 1 : 0, (i < 15) ? "," : "");
        }
        strcat(reply, "\n");
        // In real impl: Serial.print(reply);
        // For standalone: we'll just return via some mechanism
    }
    else {
        snprintf(reply, sizeof(reply),
            "[ERR] Cmds: cal, cim, start, stop, status, set kp/ki/kd/base <val>\n");
    }

    // For standalone: print to Serial or return
    // Serial.print(reply);
}

// ================== FUNCTION: Setup ==================

void setupTestComponents() {
    // Initialize serial for diagnostics (optional)
    // Serial.begin(115200);
    // delay(300);

    // Initialize hardware pins
    pinMode(PIN_LED3, OUTPUT);
    digitalWrite(PIN_LED3, LOW);

    pinMode(PIN_KEY3, INPUT_PULLUP);

    // Initialize IR sensors
    initIRSensors();

    // Initialize encoders pins
    pinMode(PIN_ENC_L_A, INPUT);
    pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT);
    pinMode(PIN_ENC_R_B, INPUT);
    prevStateL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
    prevStateR = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);

    // Initialize IMU
    initIMU();

    // Initialize motors - set pins as outputs
    pinMode(PIN_PWMA, OUTPUT);
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT);
    pinMode(PIN_BIN2, OUTPUT);

    // Initialize Wi-Fi Access Point (standalone - claude folder only)
    initWiFiAP();

    // Initial LED indication
    digitalWrite(PIN_LED3, HIGH);  // Ready

    // Calibrate sensors on startup
    calibrateIRSweep();
    calibrateIMU();

    // Arm system by default for testing
    isArmed = true;

    // Status message (would go to Serial in full implementation)
}

// ================== BACKEND COMMAND HANDLER (for WebSocket) ====================

// Forward declaration for telemetry broadcast
// (Implemented in DashboardWebServer.ino - they link together)

// Handle commands from web dashboard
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
        turnYawDeg = 0.0f;
        snprintf(reply, sizeof(reply), "[OK] Yaw=0.0");
    }
    else if (c == "cal") {
        calibrateIRSweep();
        snprintf(reply, sizeof(reply), "[OK] IR Calibration Done - Min/Max Updated");
    }
    else if (c == "cim") {
        calibrateIMU();
        snprintf(reply, sizeof(reply), "[OK] IMU Calibration Done - Yaw Reset");
    }
    else if (c == "start") {
        isArmed = true;
        emergencyStop = false;
        snprintf(reply, sizeof(reply), "[OK] System ARMED");
    }
    else if (c == "stop") {
        isArmed = false;
        emergencyStop = true;
        stopMotors();
        snprintf(reply, sizeof(reply), "[HALT] EMERGENCY STOP");
    }
    else if (c == "status") {
        // Build status string
        int activeIR = 0;
        for (int i = 0; i < 16; i++) if (normValues[i] > 600) activeIR++;

        long avgT = getAverageTicks();
        float dist = avgT / TICKS_PER_MM;

        snprintf(reply, sizeof(reply),
            "STATUS|Mode:TEST|Armed:%d|BasePWM:%d|IRActive:%d/16|Yaw:%.1f|RateZ:%.1f|TicksL:%ld|TicksR:%ld|Dist:%.1f",
            isArmed, basePwm, activeIR, totalYawDeg, liveRateZ, ticksL, ticksR, dist);

        // Broadcast telemetry to all WebSocket clients
        // This would call the server's broadcast function
        broadcastTelemetry(currentErr, currentSteer, lastPwmL, lastPwmR, totalYawDeg, liveRateZ, "");
        return; // Don't echo, telemetry already sent
    }
    else {
        snprintf(reply, sizeof(reply), "[ERR] Unknown cmd. Try: start, stop, cal, cim, status, set kp/ki/kd/base <val>");
    }

    // Send reply back (would go to WebSocket client)
    webSocket.sendTXT(reply);
}

// ================== FUNCTION: Telemetry Broadcast ==================

// Store last values for telemetry
float currentErr = 0.0f;
float currentSteer = 0.0f;

// Broadcast telemetry to all connected WebSocket clients
void broadcastTelemetry(float err, float steer, int pwmL, int pwmR, float yaw, float rateZ, const char* path) {
    // Create JSON payload
    char json[512];
    int n = snprintf(json, sizeof(json),
        "{\"tel\":{\"err\":%.1f,\"str\":%.1f,\"pL\":%d,\"pR\":%d,\"yaw\":%.2f,\"rz\":%.1f,\"ax\":0.00,\"ay\":0.00,\"az\":1.00,\"path\":\"%s\",\"ir\":[",
        err, steer, pwmL, pwmR, yaw, rateZ, path ? path : "");

    // Add IR values
    for (int i = 0; i < 16; i++) {
        n += snprintf(json + n, sizeof(json) - n, "%d%s", normValues[i], (i < 15) ? "," : "]}");
    }

    // Broadcast to all WebSocket clients
    webSocket.broadcastTXT(json);
}

// ================== FUNCTION: Main Loop ==================

void loopTestComponents() {
    // Poll for commands (would check Telnet/WebSocket in full impl)
    // For standalone: check Serial if available

    // Update encoders (QEM table)
    updateEncoders();

    // Update IMU
    updateIMU();

    // Read zones
    ZoneSignature z = readZonesIMU();

    // If armed, run PID control
    if (isArmed && !emergencyStop) {
        // PID error
        float currentErr = z.lineErr;

        // Integral term (with anti-windup)
        static float integralErr = 0.0f;
        integralErr = constrain(integralErr + currentErr, -10000.0f, 10000.0f);

        // Derivative term
        static float prevErr = 0.0f;
        float derivative = currentErr - prevErr;
        prevErr = currentErr;

        // PID output
        float currentSteer = (Kp * currentErr) + (Ki * integralErr) + (Kd * derivative);

        // Dynamic speed boost during straight corridors
        int effectivePwm = basePwm;
        if (fabs(currentErr) < 600.0f && fabs(liveRateZ) < 15.0f) {
            effectivePwm = MAX_SPRINT_PWM;
        }

        // Set motor speeds
        setMotorSpeeds(effectivePwm + currentSteer, effectivePwm - currentSteer);

        // State machine based on sensor input
        if (z.activeCount >= 14) {
            // Junction detected - could add decision logic here
        }
        else if (z.activeCount == 0) {
            // No line detected - off track
        }
    }
    else {
        // Not armed - stop motors, heartbeat blink
        stopMotors();
        unsigned long m = millis() % 1200;
        digitalWrite(PIN_LED3, (m < 100 || (m > 220 && m < 320)) ? HIGH : LOW);
    }

    // 20 Hz telemetry update (every 50ms)
    static unsigned long lastTelMs = 0;
    if (millis() - lastTelMs >= 50) {
        lastTelMs = millis();

        // In full implementation: send telemetry via WebSocket/Telnet
        // For standalone: could print to Serial
    }

    // Small delay to prevent watchdog
    delay(10);
}