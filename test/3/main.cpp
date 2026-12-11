#include <Arduino.h>
#include <Preferences.h>
#include <stdarg.h>
#include "Config.h"
#include "Sensors.h"
#include "MotorControl.h"

#if ENABLE_DASHBOARD
    #include "Dashboard.h"
#else
    #include <WiFi.h>
    #include "esp_bt.h"
#endif

// ==================== GLOBAL OBJECTS ====================
Sensors      sensors;
MotorControl motors;
Preferences  prefs;

BotState       botState = STATE_IDLE;
BotParams      params   = { DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, DEFAULT_BASE_PWM, DEFAULT_MAX_PWM, DEFAULT_LINE_MODE };
SubsystemFlags flags    = { true, true, true, true, false };
bool           nvsSaved = false;
uint16_t       paramRev = 1;
uint16_t       logRev   = 1;

char statusMsg[56]   = "Ready. Calibrate or press START PID.";
char lastTestMsg[64] = "Last Test: --";

// ==================== TERMINAL RING BUFFER ====================
#define LOG_LINES 24
#define LOG_LEN   84
char     logBuf[LOG_LINES][LOG_LEN];
uint16_t logHead  = 0;
uint16_t logCount = 0;

void logMsg(const char *fmt, ...) {
    char body[68];
    va_list args;
    va_start(args, fmt);
    vsnprintf(body, sizeof(body), fmt, args);
    va_end(args);

    uint32_t ms = millis();
    uint32_t s  = ms / 1000;
    uint32_t d  = (ms % 1000) / 100;

    char line[LOG_LEN];
    snprintf(line, sizeof(line), "[%02lu:%02lu.%lu] %s",
             (unsigned long)(s / 60), (unsigned long)(s % 60), (unsigned long)d, body);

    Serial.println(line);
    strncpy(logBuf[logHead], line, LOG_LEN - 1);
    logBuf[logHead][LOG_LEN - 1] = '\0';
    logHead = (logHead + 1) % LOG_LINES;
    if (logCount < LOG_LINES) logCount++;
    logRev++;
}

// ==================== CALIBRATION & PID RECOVERY STATE ====================
bool     chainIrAfterImu    = false;
float    sweepBaseYaw       = 0.0f;
uint32_t lastIrCalSampleMs  = 0;

bool     runPidAfterCenter  = false;
uint32_t pidLineLostMs      = 0;
uint32_t recoverBrakeUntil  = 0;
bool     recoverTurnStarted = false;
uint32_t recoverMoveStartMs = 0;
float    recoverHoldYaw     = 0.0f;
uint32_t brakeUntilMs       = 0; // Active short-brake window when stopping

// Thread-safe sync between Core 0 & Core 1
portMUX_TYPE  syncMux    = portMUX_INITIALIZER_UNLOCKED;
BotCommand    pendingCmd = { CMD_NONE };
TelemetryData sharedTel  = {};

// Push Button & Loop Timing
bool     lastBtnRaw  = false;
uint32_t lastBtnMs   = 0;
uint32_t lastLoopUs  = 0;
uint32_t loopCounter = 0;
uint32_t lastHzMs    = 0;
uint16_t currentHz   = 0;
uint32_t lastTelMs   = 0;

// ==================== DASHBOARD CALLBACKS ====================
#if ENABLE_DASHBOARD
void dashboardPushCommand(const BotCommand &cmd) {
    portENTER_CRITICAL(&syncMux);
    pendingCmd = cmd;
    portEXIT_CRITICAL(&syncMux);
}

void dashboardGetTelemetry(TelemetryData &out) {
    portENTER_CRITICAL(&syncMux);
    out = sharedTel;
    portEXIT_CRITICAL(&syncMux);
}

void dashboardBuildLogsJson(String &outJson) {
    outJson.reserve(2200);
    outJson = "{\"logs\":[";
    uint16_t start = (logCount < LOG_LINES) ? 0 : logHead;
    for (uint16_t i = 0; i < logCount; i++) {
        if (i > 0) outJson += ',';
        uint16_t idx = (start + i) % LOG_LINES;
        outJson += '"';
        for (const char *p = logBuf[idx]; *p; p++) {
            if (*p == '"' || *p == '\\') outJson += '\\';
            outJson += *p;
        }
        outJson += '"';
    }
    outJson += "]}";
}
#endif

// ==================== HELPERS & NVS ====================
void setStatus(const char *msg) {
    strncpy(statusMsg, msg, sizeof(statusMsg) - 1);
    statusMsg[sizeof(statusMsg) - 1] = '\0';
}

void setLedHardware(bool on) {
    flags.ledOn = on;
    digitalWrite(PIN_LED3, on ? HIGH : LOW);
}

void stopWithBrake(uint32_t holdMs = 100) {
    motors.brake();
    brakeUntilMs = millis() + holdMs;
}

void applyCodeDefaults() {
    params = { DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, DEFAULT_BASE_PWM, DEFAULT_MAX_PWM, DEFAULT_LINE_MODE };
}

void loadParamsNVS() {
    prefs.begin("projectx", true);
    nvsSaved = prefs.getBool("saved", false);
    if (nvsSaved) {
        params.kp       = prefs.getFloat("kp",   DEFAULT_KP);
        params.ki       = prefs.getFloat("ki",   DEFAULT_KI);
        params.kd       = prefs.getFloat("kd",   DEFAULT_KD);
        params.basePwm  = prefs.getShort("base", DEFAULT_BASE_PWM);
        params.maxPwm   = prefs.getShort("max",  DEFAULT_MAX_PWM);
        params.lineMode = prefs.getUChar("lm",   DEFAULT_LINE_MODE);
    } else {
        applyCodeDefaults();
    }
    prefs.end();
    paramRev++;
}

void saveParamsNVS() {
    prefs.begin("projectx", false);
    prefs.putBool("saved", true);
    prefs.putFloat("kp",   params.kp);
    prefs.putFloat("ki",   params.ki);
    prefs.putFloat("kd",   params.kd);
    prefs.putShort("base", params.basePwm);
    prefs.putShort("max",  params.maxPwm);
    prefs.putUChar("lm",   params.lineMode);
    prefs.end();
    nvsSaved = true;
    paramRev++;
    setStatus("Params saved to ESP32 Flash!");
    logMsg("NVS: Saved Kp=%.3f Ki=%.4f Kd=%.3f Base=%d Max=%d",
           params.kp, params.ki, params.kd, params.basePwm, params.maxPwm);
}

void clearParamsNVS() {
    prefs.begin("projectx", false);
    prefs.clear();
    prefs.end();
    prefs.begin("polar", false);
    prefs.clear();
    prefs.end();
    sensors.yawSign = YAW_SIGN;
    sensors.encLDir = ENC_L_DIR;
    sensors.encRDir = ENC_R_DIR;
    nvsSaved = false;
    applyCodeDefaults();
    paramRev++;
    setStatus("Flash cleared! Using code defaults.");
    logMsg("NVS: Cleared Flash -> code defaults restored.");
}

void applyFlags(const SubsystemFlags &f) {
    flags = f;
    sensors.setIrEnabled(flags.irOn);
    sensors.setImuEnabled(flags.imuOn);
    sensors.setEncEnabled(flags.encOn);
    motors.setEnabled(flags.motorOn);
    digitalWrite(PIN_LED3, flags.ledOn ? HIGH : LOW);
}

void emergencyStop(const char *reason) {
    stopWithBrake(100);
    motors.resetPID();
    chainIrAfterImu    = false;
    runPidAfterCenter  = false;
    recoverTurnStarted = false;
    pidLineLostMs      = 0;
    botState = STATE_ESTOP;
    setStatus(reason);
    logMsg("STOP: %s", reason);
}

// ==================== POLARITY (auto-detected, kept in Flash) ====================
uint8_t yawRetry = 0;
float   turnRequestDeg = 0.0f;

void loadPolarity() {
    prefs.begin("polar", false);
    sensors.yawSign = prefs.getFloat("yaw", YAW_SIGN);
    sensors.encLDir = prefs.getChar("el", ENC_L_DIR);
    sensors.encRDir = prefs.getChar("er", ENC_R_DIR);
    prefs.end();
}

void savePolarity() {
    prefs.begin("polar", false);
    prefs.putFloat("yaw", sensors.yawSign);
    prefs.putChar("el", sensors.encLDir);
    prefs.putChar("er", sensors.encRDir);
    prefs.end();
}

// expL / expR = +1 or -1: direction each wheel is being driven
void fixEncoderSigns(int expL, int expR) {
    if (!flags.encOn) return;
    float dL, dR, dAvg;
    sensors.getDistancesMM(dL, dR, dAvg);
    bool changed = false;
    if (dL * expL < -8.0f) { sensors.flipEncL(); changed = true; logMsg("ENC: Left sign auto-flipped"); }
    if (dR * expR < -8.0f) { sensors.flipEncR(); changed = true; logMsg("ENC: Right sign auto-flipped"); }
    if (changed) savePolarity();
}

const char *moveName(MoveResult r) {
    switch (r) {
        case MOVE_OK:        return "OK";
        case MOVE_TIMEOUT:   return "TIMEOUT";
        case MOVE_WRONG_DIR: return "WRONG_DIR";
        case MOVE_NO_MOTION: return "NO_MOTION";
        default:             return "RUN";
    }
}

// First wrong-direction event: flip gyro sign and let the caller restart
bool retryWithFlippedYaw(MoveResult r) {
    if (r != MOVE_WRONG_DIR || yawRetry > 0) return false;
    yawRetry++;
    motors.stop();
    sensors.flipYawSign();
    savePolarity();
    logMsg("IMU: Yaw sign auto-flipped, retrying");
    return true;
}

// ==================== ACTION STARTERS ====================
void beginImuCalib(bool doIrNext) {
    if (!flags.imuOn || !sensors.imuFound) {
        setStatus("Enable IMU toggle (or check wiring)!");
        logMsg("ERROR: IMU not found or disabled!");
        return;
    }
    motors.stop();
    brakeUntilMs      = 0;
    runPidAfterCenter = false;
    chainIrAfterImu   = doIrNext;
    sensors.startImuCalibration();
    botState = STATE_CALIB_IMU;
    setStatus("Calibrating IMU... Keep bot STILL!");
    logMsg("CALIB: Calibrating IMU (Keep bot STILL)...");
}

void beginIrAutoCalib() {
    if (!flags.irOn || !flags.motorOn) {
        setStatus("Enable IR & Motors toggles first!");
        return;
    }
    if (!sensors.imuCalibrated) {
        if (flags.imuOn && sensors.imuFound) {
            beginImuCalib(true);
            return;
        }
        setStatus("Enable IMU for 360 IR calib!");
        return;
    }
    motors.stop();
    brakeUntilMs      = 0;
    runPidAfterCenter = false;
    sensors.resetIrCalibration();
    sweepBaseYaw = sensors.yawDeg;
    lastIrCalSampleMs = 0;
    yawRetry = 0;
    sensors.resetEncoders();

    motors.startTurn(sweepBaseYaw, IR_CALIB_TURN_DEG, IR_CALIB_TIMEOUT_MS);
    botState = STATE_CALIB_IR;
    setStatus("IR Calib: Spinning 360 deg...");
    logMsg("CALIB: Spinning 360 deg for IR calibration...");
}

void launchPidNow() {
    if (!flags.irOn || !flags.motorOn) {
        setStatus("Enable IR & Motors first!");
        return;
    }
    brakeUntilMs  = 0;
    motors.resetPID();
    pidLineLostMs = 0;
    botState = STATE_PID_RUN;
    setStatus("PID Line Follow Running");
    logMsg("PID: Running (Base=%d Max=%d Kp=%.3f Ki=%.4f Kd=%.3f)",
           params.basePwm, params.maxPwm, params.kp, params.ki, params.kd);
}

void launchCenterLine(bool autoPidAfter) {
    if (!flags.irOn || !flags.motorOn) {
        setStatus("Enable IR & Motors first!");
        return;
    }
    sensors.updateIR(params.lineMode);
    sensors.updateIMU();

    brakeUntilMs      = 0;
    yawRetry          = 0;
    runPidAfterCenter = autoPidAfter;
    bool useImu       = (flags.imuOn && sensors.imuFound);
    motors.startCenterLine(sensors.yawDeg, sensors.lineDetected, useImu);
    botState = STATE_CENTER_LINE;

    if (!sensors.lineDetected) {
        setStatus("No line -> Rotating 360 to find line...");
        logMsg("CENTER: No line -> Spinning up to 360 deg%s",
               autoPidAfter ? " -> PID" : "");
    } else {
        setStatus(autoPidAfter ? "PID: Centering on line first..." : "Centering robot on line...");
        logMsg("CENTER: Rotating to center line (Start Err=%+d)%s",
               sensors.irErr, autoPidAfter ? " -> PID" : "");
    }
}

// Physical GPIO 5 button (on release): Clear Flash + Calibrate IMU & IR
void handleButtonClearAndCalib() {
    motors.stop();
    motors.resetPID();
    brakeUntilMs       = 0;
    runPidAfterCenter  = false;
    recoverTurnStarted = false;
    pidLineLostMs      = 0;
    chainIrAfterImu    = false;
    botState           = STATE_IDLE;
    clearParamsNVS();
    logMsg("BTN P5: Flash cleared -> Starting IMU + IR Calib");
    beginImuCalib(true);
}

// ==================== COMMAND HANDLER ====================
void processCommand(const BotCommand &cmd) {
    switch (cmd.type) {
        case CMD_ESTOP:       emergencyStop("STOPPED"); break;
        case CMD_RUN_PID:     launchCenterLine(true); break;   // Search/Center first -> then PID
        case CMD_CENTER_LINE: launchCenterLine(false); break;  // Search/Center only
        case CMD_CALIB_IMU:   beginImuCalib(false); break;
        case CMD_CALIB_IR:    beginIrAutoCalib(); break;
        case CMD_CALIB_BOTH:  beginImuCalib(true); break;

        case CMD_ZERO_YAW:
            sensors.zeroYaw();
            setStatus("IMU Yaw zeroed to 0.0 deg");
            logMsg("IMU: Yaw zeroed.");
            break;

        case CMD_ZERO_ENC:
            sensors.resetEncoders();
            setStatus("Encoders zeroed to 0.0 mm");
            logMsg("ENC: Encoders zeroed.");
            break;

        case CMD_TURN:
            if (!flags.imuOn || !flags.motorOn || !sensors.imuFound) {
                setStatus("Enable IMU & Motors for turn test!");
            } else if (!sensors.imuCalibrated) {
                setStatus("Run IMU Calib first (keep bot still)!");
                logMsg("TURN: Blocked - run IMU Calib first!");
            } else {
                brakeUntilMs = 0;
                runPidAfterCenter = false;
                yawRetry = 0;
                turnRequestDeg = cmd.value;
                motors.startTurn(sensors.yawDeg, cmd.value);
                botState = STATE_TURN_TEST;
                snprintf(statusMsg, sizeof(statusMsg), "Turning %+.0f deg...", cmd.value);
                logMsg("TEST: Turn %+.0f deg started (StartYaw=%.1f)", cmd.value, sensors.yawDeg);
            }
            break;

        case CMD_DIST:
            if (!flags.encOn || !flags.motorOn) {
                setStatus("Enable Encoders & Motors for dist test!");
            } else {
                brakeUntilMs = 0;
                runPidAfterCenter = false;
                sensors.resetEncoders();
                motors.startDist(cmd.value, sensors.yawDeg);
                botState = STATE_DIST_TEST;
                snprintf(statusMsg, sizeof(statusMsg), "Moving %.0f mm...", cmd.value);
                logMsg("TEST: Distance %.0f mm started", cmd.value);
            }
            break;

        case CMD_SET_PARAMS:
            params = cmd.params;
            params.basePwm = constrain(params.basePwm, 30, 255);
            params.maxPwm  = constrain(params.maxPwm,  60, 255);
            break;

        case CMD_SET_FLAGS:
            applyFlags(cmd.flags);
            break;

        case CMD_SAVE_NVS:
            saveParamsNVS();
            break;

        case CMD_RESET_NVS:
            applyCodeDefaults();
            paramRev++;
            setStatus("Code defaults loaded (not saved)");
            logMsg("PARAMS: Loaded code defaults.");
            break;

        case CMD_CLEAR_NVS:
            clearParamsNVS();
            break;

        default: break;
    }
}

// ==================== 360-DEG IR CALIBRATION STEPPER ====================
void runIr360Calibration(float dtSec) {
    if (millis() - lastIrCalSampleMs >= 10) {
        lastIrCalSampleMs = millis();
        sensors.calibrateIrOnce();
        sensors.updateIMU();
        digitalWrite(PIN_LED3, ((millis() / 120) % 2 == 0) ? HIGH : LOW);
    }

    MoveResult r = motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, dtSec, true);
    if (r == MOVE_RUNNING) return;

    if (retryWithFlippedYaw(r)) {
        sweepBaseYaw = sensors.yawDeg;
        sensors.resetIrCalibration();
        sensors.resetEncoders();
        motors.startTurn(sweepBaseYaw, IR_CALIB_TURN_DEG, IR_CALIB_TIMEOUT_MS);
        return;
    }

    stopWithBrake(80);
    uint8_t bad = sensors.finishIrCalibration();
    digitalWrite(PIN_LED3, flags.ledOn ? HIGH : LOW);
    float turned = sensors.yawDeg - sweepBaseYaw;

    // Clockwise spin: left wheel goes forward, right wheel backward
    if (r == MOVE_OK) fixEncoderSigns(+1, -1);

    snprintf(lastTestMsg, sizeof(lastTestMsg), "IR Calib %s | Rot:%.0f BadMask:0x%02X",
             moveName(r), turned, bad);
    logMsg("CALIB: %s", lastTestMsg);

    botState = STATE_IDLE;
    if (r != MOVE_OK)            setStatus("IR Calib: spin failed, check motors/IMU");
    else if (!sensors.irCalibrated) setStatus("IR Calib: low contrast, put bar over line");
    else if (bad)                setStatus("IR Calibrated (outer sensor backfilled)!");
    else                         setStatus("IR 360 Calibrated & Ready!");
}

// ==================== PUBLISH TELEMETRY TO CORE 0 ====================
void publishTelemetry() {
    float dL, dR, dAvg;
    int32_t eL, eR;
    sensors.getEncoders(eL, eR);
    sensors.getDistancesMM(dL, dR, dAvg);

    uint16_t mn[IR_SENSOR_COUNT], mx[IR_SENSOR_COUNT];
    sensors.copyIrMinMax(mn, mx);

    portENTER_CRITICAL(&syncMux);
    sharedTel.state         = (uint8_t)botState;
    sharedTel.loopHz        = currentHz;
    sharedTel.irCalibrated  = sensors.irCalibrated;
    sharedTel.imuCalibrated = sensors.imuCalibrated;
    sharedTel.imuFound      = sensors.imuFound;
    sharedTel.nvsSaved      = nvsSaved;
    sharedTel.lineDetected  = sensors.lineDetected;
    sharedTel.paramRev      = paramRev;
    sharedTel.logRev        = logRev;
    memcpy(sharedTel.irVal, sensors.irVal, sizeof(sharedTel.irVal));
    memcpy(sharedTel.irMin, mn, sizeof(mn));
    memcpy(sharedTel.irMax, mx, sizeof(mx));
    sharedTel.irPos         = sensors.irPos;
    sharedTel.irErr         = sensors.irErr;
    sharedTel.yawDeg        = sensors.yawDeg;
    sharedTel.gyroZ         = sensors.gyroZ_dps;
    sharedTel.encL          = eL;
    sharedTel.encR          = eR;
    sharedTel.distL         = dL;
    sharedTel.distR         = dR;
    sharedTel.distAvg       = dAvg;
    sharedTel.velL          = sensors.velL_mms;
    sharedTel.velR          = sensors.velR_mms;
    sharedTel.velAvg        = sensors.velAvg_mms;
    sharedTel.pwmL          = motors.pwmL;
    sharedTel.pwmR          = motors.pwmR;
    sharedTel.pTerm         = motors.pTerm;
    sharedTel.iTerm         = motors.iTerm;
    sharedTel.dTerm         = motors.dTerm;
    sharedTel.flags         = flags;
    sharedTel.params        = params;
    strncpy(sharedTel.statusMsg,   statusMsg,   sizeof(sharedTel.statusMsg));
    strncpy(sharedTel.lastTestMsg, lastTestMsg, sizeof(sharedTel.lastTestMsg));
    portEXIT_CRITICAL(&syncMux);
}

// ==================== SETUP & CORE 1 LOOP ====================
void setup() {
    Serial.begin(115200);
    pinMode(PIN_LED3, OUTPUT);
    pinMode(PIN_KEY3, INPUT_PULLUP);
    setLedHardware(false);

    logMsg("BOOT: ProjectX Bot Initializing...");
    loadParamsNVS();
    loadPolarity();
    motors.begin();
    sensors.begin();
    applyFlags(flags);

    logMsg("IMU: %s", sensors.imuFound ? "LSM6DSO Detected OK" : "NOT FOUND (Check SDA=21, SCL=22)");

    #if ENABLE_DASHBOARD
        dashboardBegin();
        logMsg("WIFI: Dashboard -> http://192.168.4.1 (SSID: %s)", WIFI_AP_SSID);
    #else
        WiFi.mode(WIFI_OFF);
        btStop();
        logMsg("WIFI OFF");
    #endif

    lastLoopUs = micros();
    lastHzMs   = millis();
}

void loop() {
    // 0. Poll 416 Hz IMU continuously so zero gyro samples are dropped!
    if (botState != STATE_CALIB_IMU) {
        sensors.updateIMU();
    }

    // 0b. Serial Monitor 'e' / 'E' Emergency Stop
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == 'e' || c == 'E') {
            emergencyStop("EMERGENCY STOP (Key E)");
        }
    }

    // 1. Physical Push Button (GPIO 5) -> Clear Flash + Calib IMU & IR on RELEASE
    bool nowBtn = (digitalRead(PIN_KEY3) == LOW);
    if (!nowBtn && lastBtnRaw && (millis() - lastBtnMs > 250)) {
        lastBtnMs = millis();
        handleButtonClearAndCalib();
    }
    lastBtnRaw = nowBtn;

    // 2. Fetch Dashboard Commands
    BotCommand cmd = { CMD_NONE };
    portENTER_CRITICAL(&syncMux);
    if (pendingCmd.type != CMD_NONE) {
        cmd = pendingCmd;
        pendingCmd.type = CMD_NONE;
    }
    portEXIT_CRITICAL(&syncMux);
    if (cmd.type != CMD_NONE) processCommand(cmd);

    // 3. Fixed-Rate Control Loop (250 Hz on Core 1)
    uint32_t nowUs = micros();
    if (nowUs - lastLoopUs < CONTROL_DT_US) return;
    float dtSec = (nowUs - lastLoopUs) * 1e-6f;
    lastLoopUs = nowUs;

    loopCounter++;
    if (millis() - lastHzMs >= 1000) {
        currentHz = (uint16_t)loopCounter;
        loopCounter = 0;
        lastHzMs = millis();
    }

    // 4. Sensor Updates & Active State Machine
    sensors.updateVelocity();

    if (botState == STATE_CALIB_IMU) {
        int spread = 0;
        digitalWrite(PIN_LED3, ((millis() / 100) % 2 == 0) ? HIGH : LOW);
        if (sensors.stepImuCalibration(spread)) {
            digitalWrite(PIN_LED3, flags.ledOn ? HIGH : LOW);
            snprintf(lastTestMsg, sizeof(lastTestMsg), "IMU Calib OK | Spread: %d LSB", spread);
            logMsg("CALIB: IMU OK (Spread=%d LSB, Yaw=0.0)", spread);
            if (chainIrAfterImu) {
                chainIrAfterImu = false;
                beginIrAutoCalib();
            } else {
                botState = STATE_IDLE;
                setStatus("IMU Calibrated (0.0 deg locked)!");
            }
        }
    } else if (botState == STATE_CALIB_IR) {
        runIr360Calibration(dtSec);
    } else if (botState == STATE_TURN_TEST) {
        // Skip updateIR() here so QTR never blocks the 416 Hz gyro!
        MoveResult r = motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, dtSec);
        if (retryWithFlippedYaw(r)) {
            float target = -motors.getStartYaw() + turnRequestDeg;
            motors.startTurn(sensors.yawDeg, target - sensors.yawDeg);
        } else if (r != MOVE_RUNNING) {
            stopWithBrake(80);
            snprintf(lastTestMsg, sizeof(lastTestMsg), "Turn %s | Tgt:%.1f Act:%.1f (%+.1f)",
                     moveName(r), motors.getTargetYaw(), sensors.yawDeg,
                     sensors.yawDeg - motors.getTargetYaw());
            logMsg("TEST: %s", lastTestMsg);
            botState = STATE_IDLE;
            setStatus(r == MOVE_OK ? "Turn test complete" : "Turn failed, see log");
        }
    } else if (botState == STATE_PID_RECOVER_TURN) {
        // Hold brief active brake so forward momentum dies before spinning 180 deg
        if (!recoverTurnStarted) {
            if (millis() < recoverBrakeUntil) {
                motors.brake();
            } else {
                recoverTurnStarted = true;
                yawRetry = 0;
                turnRequestDeg = 180.0f;
                motors.startTurn(sensors.yawDeg, 180.0f);
            }
        } else {
            MoveResult r = motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, dtSec);
            if (retryWithFlippedYaw(r)) {
                float target = -motors.getStartYaw() + turnRequestDeg;
                motors.startTurn(sensors.yawDeg, target - sensors.yawDeg);
            } else if (r == MOVE_OK) {
                motors.brake();
                recoverMoveStartMs = millis();
                recoverHoldYaw     = sensors.yawDeg;
                botState           = STATE_PID_RECOVER_MOVE;
                setStatus("SAFETY: 180 done -> Searching line (50ms)");
                logMsg("SAFETY: 180 done -> Moving forward (50ms)");
            } else if (r != MOVE_RUNNING) {
                stopWithBrake(100);
                botState = STATE_IDLE;
                snprintf(lastTestMsg, sizeof(lastTestMsg), "Safety 180 %s", moveName(r));
                logMsg("SAFETY: 180 turn failed (%s) -> Stopped", moveName(r));
                setStatus("SAFETY STOP: 180 turn failed");
            }
        }
    } else if (botState == STATE_DIST_TEST) {
        // Skip updateIR() here for clean high-rate encoder + IMU control
        int dir = (motors.getTargetDist() >= 0.0f) ? 1 : -1;
        fixEncoderSigns(dir, dir);
        float dL, dR, dAvg;
        sensors.getDistancesMM(dL, dR, dAvg);
        bool yawHold = (flags.imuOn && sensors.imuCalibrated);
        MoveResult r = motors.stepDist(dAvg, dL, dR, sensors.velAvg_mms, sensors.yawDeg, yawHold, dtSec);
        if (r != MOVE_RUNNING) {
            stopWithBrake(80);
            snprintf(lastTestMsg, sizeof(lastTestMsg), "Dist %s | T:%.0f A:%.1f L:%.0f R:%.0f",
                     moveName(r), motors.getTargetDist(), dAvg, dL, dR);
            logMsg("TEST: %s", lastTestMsg);
            botState = STATE_IDLE;
            setStatus(r == MOVE_OK ? "Distance test complete" : "Dist failed, see log");
        }
    } else {
        // States that use IR: IDLE, PID_RUN, CENTER_LINE, PID_RECOVER_MOVE, ESTOP
        sensors.updateIR(params.lineMode);

        if (botState == STATE_PID_RUN) {
            if (sensors.lineDetected) {
                pidLineLostMs = 0;
                motors.stepLinePID(sensors.irErr, dtSec, params);
            } else {
                if (pidLineLostMs == 0) pidLineLostMs = millis();
                if (millis() - pidLineLostMs >= LINE_LOST_STOP_MS) {
                    motors.brake();
                    pidLineLostMs = 0;
                    if (!flags.imuOn || !sensors.imuFound) {
                        stopWithBrake(100);
                        botState = STATE_IDLE;
                        setStatus("SAFETY STOP: Line lost (IMU disabled)");
                        logMsg("SAFETY: Line lost 10ms - IMU disabled, stopped.");
                    } else {
                        recoverBrakeUntil  = millis() + 80;
                        recoverTurnStarted = false;
                        botState = STATE_PID_RECOVER_TURN;
                        setStatus("SAFETY: Line lost -> Braking + 180 deg");
                        logMsg("SAFETY: Line lost 10ms -> Brake & 180 turn");
                    }
                } else {
                    // During the 10 ms debounce, hold brake so fake ±3500 err doesn't jerk the car
                    motors.brake();
                }
            }
        } else if (botState == STATE_PID_RECOVER_MOVE) {
            if (sensors.lineDetected) {
                pidLineLostMs = 0;
                motors.resetPID();
                botState = STATE_PID_RUN;
                setStatus("PID: Line re-acquired!");
                logMsg("SAFETY: Line detected after 180 -> Resuming PID");
            } else if (millis() - recoverMoveStartMs >= POST_TURN_SEARCH_MS) {
                stopWithBrake(100);
                botState = STATE_IDLE;
                setStatus("SAFETY STOP: No line 50ms after 180");
                logMsg("SAFETY: No line for 50ms after 180 -> Stopped");
            } else {
                int base = constrain((int)params.basePwm, 65, (int)params.maxPwm);
                float corr = (flags.imuOn && sensors.imuFound)
                                 ? constrain((recoverHoldYaw - sensors.yawDeg) * 2.5f, -30.0f, 30.0f)
                                 : 0.0f;
                motors.setMotors((int)roundf(base + corr), (int)roundf(base - corr));
            }
        } else if (botState == STATE_CENTER_LINE) {
            sensors.updateIMU(); // Keep 416 Hz gyro fresh after QTR read
            const char *reason = nullptr;
            bool useImu = (flags.imuOn && sensors.imuFound);
            CenterResult r = motors.stepCenterLine(sensors.lineDetected, sensors.irErr,
                                                   sensors.yawDeg, sensors.gyroZ_dps,
                                                   useImu, dtSec, reason);
            if (r == CENTER_WRONG_DIR) {
                if (retryWithFlippedYaw(MOVE_WRONG_DIR)) {
                    motors.startCenterLine(sensors.yawDeg, sensors.lineDetected, useImu);
                } else {
                    runPidAfterCenter = false;
                    stopWithBrake(100);
                    setStatus("Center FAILED: Wrong gyro direction");
                    logMsg("CENTER: Wrong gyro direction");
                    botState = STATE_IDLE;
                }
            } else if (r == CENTER_FAILED) {
                runPidAfterCenter = false;
                stopWithBrake(100);
                snprintf(lastTestMsg, sizeof(lastTestMsg), "Center FAILED: %s", reason ? reason : "Error");
                setStatus(reason ? reason : "Center failed");
                logMsg("CENTER: %s", lastTestMsg);
                botState = STATE_IDLE;
            } else if (r == CENTER_OK) {
                snprintf(lastTestMsg, sizeof(lastTestMsg), "Line Centered! Final Err: %+d", sensors.irErr);
                logMsg("CENTER: %s", lastTestMsg);
                if (runPidAfterCenter) {
                    runPidAfterCenter = false;
                    launchPidNow();
                } else {
                    stopWithBrake(80);
                    setStatus("Line Centered!");
                    botState = STATE_IDLE;
                }
            }
        } else {
            // STATE_IDLE or STATE_ESTOP: hold short-brake briefly, then release to freewheel
            if (millis() < brakeUntilMs) motors.brake();
            else motors.stop();
        }
    }

    // 5. Publish Telemetry Snapshot (~33 Hz)
    if (millis() - lastTelMs >= 30) {
        lastTelMs = millis();
        publishTelemetry();
    }
}