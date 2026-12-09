#include <Arduino.h>
#include <Preferences.h>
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

char statusMsg[48]   = "Ready. Press START or GPIO 5.";
char lastTestMsg[64] = "Last Turn / Distance Test: --";

// Chained calibration flags (START AUTO -> IMU -> IR -> PID)
bool chainIrAfterImu   = false;
bool chainPidAfterIr   = false;

// IR Auto-Sweep State Machine
enum IrSweepStep : uint8_t {
    SWEEP_FWD = 0,
    SWEEP_PLUS90,
    SWEEP_MINUS180,
    SWEEP_RETURN0,
    SWEEP_BACK
};
IrSweepStep sweepStep = SWEEP_FWD;
float       sweepBaseYaw = 0.0f;
uint32_t    lastIrCalSampleMs = 0;

// Thread-safe sync between Core 0 (Dashboard) and Core 1 (Control)
portMUX_TYPE  syncMux = portMUX_INITIALIZER_UNLOCKED;
BotCommand    pendingCmd = { CMD_NONE };
TelemetryData sharedTel  = {};

// Push Button Debounce
bool     lastBtnRaw   = false;
uint32_t lastBtnMs    = 0;

// Loop timing
uint32_t lastLoopUs   = 0;
uint32_t loopCounter  = 0;
uint32_t lastHzMs     = 0;
uint16_t currentHz    = 0;
uint32_t lastTelMs    = 0;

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
#endif

// ==================== HELPERS ====================
void setStatus(const char *msg) {
    strncpy(statusMsg, msg, sizeof(statusMsg) - 1);
    statusMsg[sizeof(statusMsg) - 1] = '\0';
}

void setLedHardware(bool on) {
    digitalWrite(PIN_LED3, on ? HIGH : LOW);
}

void loadParamsNVS() {
    prefs.begin("projectx", true);
    params.kp       = prefs.getFloat("kp",   DEFAULT_KP);
    params.ki       = prefs.getFloat("ki",   DEFAULT_KI);
    params.kd       = prefs.getFloat("kd",   DEFAULT_KD);
    params.basePwm  = prefs.getShort("base", DEFAULT_BASE_PWM);
    params.maxPwm   = prefs.getShort("max",  DEFAULT_MAX_PWM);
    params.lineMode = prefs.getUChar("lm",   DEFAULT_LINE_MODE);
    prefs.end();
}

void saveParamsNVS() {
    prefs.begin("projectx", false);
    prefs.putFloat("kp",   params.kp);
    prefs.putFloat("ki",   params.ki);
    prefs.putFloat("kd",   params.kd);
    prefs.putShort("base", params.basePwm);
    prefs.putShort("max",  params.maxPwm);
    prefs.putUChar("lm",   params.lineMode);
    prefs.end();
    setStatus("Params saved to ESP32 Flash!");
}

void applyFlags(const SubsystemFlags &f) {
    flags = f;
    sensors.setIrEnabled(flags.irOn);
    sensors.setImuEnabled(flags.imuOn);
    sensors.setEncEnabled(flags.encOn);
    motors.setEnabled(flags.motorOn);
    setLedHardware(flags.ledOn);
}

void emergencyStop(const char *reason) {
    motors.stop();
    motors.resetPID();
    chainIrAfterImu = false;
    chainPidAfterIr = false;
    botState = STATE_ESTOP;
    setLedHardware(flags.ledOn);
    setStatus(reason);
}

// ==================== ACTION STARTERS ====================
void beginImuCalib(bool doIrNext, bool doPidNext) {
    if (!flags.imuOn || !sensors.imuFound) {
        setStatus("Enable IMU toggle (or check wiring)!");
        return;
    }
    motors.stop();
    chainIrAfterImu = doIrNext;
    chainPidAfterIr = doPidNext;
    sensors.startImuCalibration();
    botState = STATE_CALIB_IMU;
    setStatus("Calibrating IMU... Keep bot STILL!");
}

void beginIrAutoCalib(bool doPidNext) {
    if (!flags.irOn || !flags.motorOn) {
        setStatus("Enable IR & Motors toggles first!");
        return;
    }
    // Auto-calibrate IMU first if not calibrated yet (needed for +90 / -180 sweep)
    if (!sensors.imuCalibrated) {
        if (flags.imuOn && sensors.imuFound) {
            beginImuCalib(true, doPidNext);
            return;
        }
        setStatus("Enable IMU toggle for auto-sweep!");
        return;
    }
    motors.stop();
    chainPidAfterIr = doPidNext;
    sensors.resetIrCalibration();
    sensors.resetEncoders();
    sweepBaseYaw = sensors.yawDeg;
    lastIrCalSampleMs = 0;

    if (flags.encOn) {
        sweepStep = SWEEP_FWD;
        motors.startDist(IR_CALIB_FWD_MM, sweepBaseYaw, DIST_TEST_PWM);
        setStatus("IR Calib: +15mm forward...");
    } else {
        sweepStep = SWEEP_PLUS90;
        motors.startTurn(sweepBaseYaw, 90.0f, IR_CALIB_TURN_PWM);
        setStatus("IR Calib: Sweeping +90 deg...");
    }
    botState = STATE_CALIB_IR;
}

void beginPidRun() {
    if (!flags.irOn || !flags.motorOn) {
        setStatus("Enable IR & Motors toggles first!");
        return;
    }
    motors.resetPID();
    botState = STATE_PID_RUN;
    setStatus(sensors.irCalibrated ? "PID Running (Calibrated)" : "PID Running (RAW IR!)");
}

void triggerStartButton() {
    // If already busy -> immediate E-STOP
    if (botState != STATE_IDLE && botState != STATE_ESTOP) {
        emergencyStop("Stopped by START/Button");
        return;
    }
    // If uncalibrated -> auto IMU calib -> IR auto-sweep -> PID Run
    if (!sensors.imuCalibrated || !sensors.irCalibrated) {
        if (!sensors.imuCalibrated) beginImuCalib(true, true);
        else                        beginIrAutoCalib(true);
    } else {
        beginPidRun();
    }
}

void processCommand(const BotCommand &cmd) {
    switch (cmd.type) {
        case CMD_ESTOP:
            emergencyStop("EMERGENCY STOP!");
            break;
        case CMD_START_AUTO:
            triggerStartButton();
            break;
        case CMD_RUN_PID:
            beginPidRun();
            break;
        case CMD_CALIB_IMU:
            beginImuCalib(false, false);
            break;
        case CMD_CALIB_IR:
            beginIrAutoCalib(false);
            break;
        case CMD_CALIB_BOTH:
            beginImuCalib(true, false);
            break;
        case CMD_ZERO_YAW:
            sensors.zeroYaw();
            setStatus("IMU Yaw zeroed to 0.0 deg");
            break;
        case CMD_ZERO_ENC:
            sensors.resetEncoders();
            setStatus("Encoders zeroed to 0.0 mm");
            break;
        case CMD_TURN:
            if (!flags.imuOn || !flags.motorOn || !sensors.imuFound) {
                setStatus("Enable IMU & Motors for turn test!");
            } else {
                motors.startTurn(sensors.yawDeg, cmd.value, TURN_TEST_MAX_PWM);
                botState = STATE_TURN_TEST;
                snprintf(statusMsg, sizeof(statusMsg), "Turning %+.0f deg...", cmd.value);
            }
            break;
        case CMD_DIST:
            if (!flags.encOn || !flags.motorOn) {
                setStatus("Enable Encoders & Motors for dist test!");
            } else {
                sensors.resetEncoders();
                motors.startDist(cmd.value, sensors.yawDeg, DIST_TEST_PWM);
                botState = STATE_DIST_TEST;
                snprintf(statusMsg, sizeof(statusMsg), "Moving %.0f mm...", cmd.value);
            }
            break;
        case CMD_SET_PARAMS:
            params = cmd.params;
            params.basePwm = constrain(params.basePwm, 40, 255);
            params.maxPwm  = constrain(params.maxPwm,  60, 255);
            break;
        case CMD_SET_FLAGS:
            applyFlags(cmd.flags);
            break;
        case CMD_SAVE_NVS:
            saveParamsNVS();
            break;
        case CMD_RESET_NVS:
            params = { DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, DEFAULT_BASE_PWM, DEFAULT_MAX_PWM, DEFAULT_LINE_MODE };
            saveParamsNVS();
            setStatus("Defaults restored & saved");
            break;
        default: break;
    }
}

// ==================== IR AUTO-SWEEP STEPPER ====================
void runIrSweepStateMachine() {
    // Sample QTR calibration every 30ms without stalling IMU
    if (millis() - lastIrCalSampleMs >= 30) {
        lastIrCalSampleMs = millis();
        sensors.updateIMU();
        sensors.calibrateIrOnce();
        sensors.updateIMU();
        setLedHardware((millis() / 120) % 2 == 0);
    }

    bool timedOut = false;
    float dL, dR, dAvg;
    sensors.getDistancesMM(dL, dR, dAvg);

    switch (sweepStep) {
        case SWEEP_FWD:
            if (motors.stepDist(dAvg, sensors.yawDeg, true, timedOut)) {
                sweepStep = SWEEP_PLUS90;
                motors.startTurn(sweepBaseYaw, +90.0f, IR_CALIB_TURN_PWM);
                setStatus("IR Calib: Sweeping +90 deg...");
            }
            break;

        case SWEEP_PLUS90:
            if (motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, timedOut)) {
                sweepStep = SWEEP_MINUS180;
                // From +90 deg sweep full -180 deg to -90 deg
                motors.startTurn(sensors.yawDeg, -180.0f, IR_CALIB_TURN_PWM);
                setStatus("IR Calib: Sweeping -180 deg...");
            }
            break;

        case SWEEP_MINUS180:
            if (motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, timedOut)) {
                sweepStep = SWEEP_RETURN0;
                // Return smoothly back to original 0 deg heading
                motors.startTurn(sensors.yawDeg, sweepBaseYaw - sensors.yawDeg, IR_CALIB_TURN_PWM);
                setStatus("IR Calib: Returning to 0 deg...");
            }
            break;

        case SWEEP_RETURN0:
            if (motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, timedOut)) {
                if (flags.encOn) {
                    sweepStep = SWEEP_BACK;
                    sensors.resetEncoders();
                    motors.startDist(-IR_CALIB_FWD_MM, sweepBaseYaw, DIST_TEST_PWM);
                    setStatus("IR Calib: Returning -15mm...");
                } else {
                    motors.stop();
                    sensors.finishIrCalibration();
                    setLedHardware(flags.ledOn);
                    if (chainPidAfterIr) { chainPidAfterIr = false; beginPidRun(); }
                    else { botState = STATE_IDLE; setStatus("IR Calibrated!"); }
                }
            }
            break;

        case SWEEP_BACK:
            if (motors.stepDist(dAvg, sensors.yawDeg, true, timedOut)) {
                motors.stop();
                sensors.finishIrCalibration();
                sensors.resetEncoders();
                setLedHardware(flags.ledOn);
                if (chainPidAfterIr) {
                    chainPidAfterIr = false;
                    beginPidRun();
                } else {
                    botState = STATE_IDLE;
                    setStatus("IR + IMU Calibrated & Ready!");
                }
            }
            break;
    }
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

    loadParamsNVS();
    motors.begin();
    sensors.begin();
    applyFlags(flags);

    #if ENABLE_DASHBOARD
        dashboardBegin();
    #else
        // Competition Day: Radio completely disabled
        WiFi.mode(WIFI_OFF);
        btStop();
        Serial.println("COMPETITION MODE: Wi-Fi & BT OFF");
    #endif

    lastLoopUs = micros();
    lastHzMs   = millis();
}

void loop() {
    // 1. Physical Push Button (GPIO 5) single click -> Start / E-Stop
    bool nowBtn = (digitalRead(PIN_KEY3) == LOW);
    if (nowBtn && !lastBtnRaw && (millis() - lastBtnMs > 250)) {
        lastBtnMs = millis();
        triggerStartButton();
    }
    lastBtnRaw = nowBtn;

    // 2. Fetch Dashboard Commands (non-blocking)
    BotCommand cmd = { CMD_NONE };
    portENTER_CRITICAL(&syncMux);
    if (pendingCmd.type != CMD_NONE) {
        cmd = pendingCmd;
        pendingCmd.type = CMD_NONE;
    }
    portEXIT_CRITICAL(&syncMux);
    if (cmd.type != CMD_NONE) processCommand(cmd);

    // 3. Fixed-Rate Control Loop (250 Hz = 4000 us on Core 1)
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

    // 4. Sensor Updates (only enabled subsystems run!)
    sensors.updateVelocity();

    if (botState == STATE_CALIB_IMU) {
        int spread = 0;
        setLedHardware((millis() / 100) % 2 == 0);
        if (sensors.stepImuCalibration(spread)) {
            setLedHardware(flags.ledOn);
            snprintf(lastTestMsg, sizeof(lastTestMsg), "IMU Calib OK | Noise Spread: %d LSB", spread);
            if (chainIrAfterImu) {
                chainIrAfterImu = false;
                beginIrAutoCalib(chainPidAfterIr);
            } else {
                botState = STATE_IDLE;
                setStatus("IMU Calibrated (0.0 deg locked)!");
            }
        }
    } else if (botState == STATE_CALIB_IR) {
        sensors.updateIMU();
        runIrSweepStateMachine();
    } else {
        sensors.updateIMU();
        sensors.updateIR(params.lineMode);

        if (botState == STATE_PID_RUN) {
            motors.stepLinePID(sensors.irErr, dtSec, params);
        } else if (botState == STATE_TURN_TEST) {
            bool to = false;
            if (motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, to)) {
                float err = sensors.yawDeg - motors.getTargetYaw();
                snprintf(lastTestMsg, sizeof(lastTestMsg), "Turn %s | Target:%.1f Actual:%.1f (Err:%+.2f deg)",
                         to ? "TIMEOUT" : "OK", motors.getTargetYaw(), sensors.yawDeg, err);
                botState = STATE_IDLE;
                setStatus("Turn test complete");
            }
        } else if (botState == STATE_DIST_TEST) {
            float dL, dR, dAvg;
            sensors.getDistancesMM(dL, dR, dAvg);
            bool to = false;
            bool yawHold = (flags.imuOn && sensors.imuCalibrated);
            if (motors.stepDist(dAvg, sensors.yawDeg, yawHold, to)) {
                float err = dAvg - motors.getTargetDist();
                snprintf(lastTestMsg, sizeof(lastTestMsg), "Dist %s | Target:%.0f Actual:%.1f (Err:%+.1fmm)",
                         to ? "TIMEOUT" : "OK", motors.getTargetDist(), dAvg, err);
                botState = STATE_IDLE;
                setStatus("Distance test complete");
            }
        } else {
            motors.stop();
        }
    }

    // 5. Push Telemetry Snapshot every 30ms (~33 Hz) for Core 0 Dashboard
    if (millis() - lastTelMs >= 30) {
        lastTelMs = millis();
        publishTelemetry();
    }
}