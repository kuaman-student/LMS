#include <Arduino.h>
#include <Preferences.h>
#include "Config.h"
#include "Sensors.h"
#include "MotorControl.h"
#include "MazeSolver.h"

#if ENABLE_DASHBOARD
    #include "Dashboard.h"
#else
    #include <WiFi.h>
    #include "esp_bt.h"
#endif

// ==================== GLOBAL OBJECTS ====================
Sensors      sensors;
MotorControl motors;
MazeSolver   maze;
Preferences  prefs;

BotState  botState = STATE_IDLE;
BotParams params   = {
    DEFAULT_KP, DEFAULT_KI, DEFAULT_KD,
    DEFAULT_EXPLORE_PWM, DEFAULT_SPRINT_PWM, DEFAULT_MAX_PWM,
    DEFAULT_LINE_MODE, MODE_DRY, PID_CASCADE, ALGO_DIJKSTRA
};

bool     nvsSaved = false;
bool     ledState = false;
bool     isError  = false;
uint16_t paramRev = 1;
uint16_t pathRev  = 1;
char     statusMsg[64] = "Ready. 1x=Calib, 2x=Dry Run, 3x=Actual Run.";

// Timer (Start -> Finish)
uint32_t runStartMs   = 0;
uint32_t elapsedRunMs = 0;
bool     timerRunning = false;

// Chained Start After Auto-Calibration
enum PostCalibAction : uint8_t { POST_NONE = 0, POST_DRY_RUN, POST_ACTUAL_RUN };
PostCalibAction postCalibAction = POST_NONE;
float           calibStartYaw   = 0.0f;
uint32_t        lastIrCalMs     = 0;

// Maze Navigation Sub-State Machine
enum NavSubState : uint8_t {
    NAV_FOLLOW = 0,
    NAV_INCH_VERIFY,
    NAV_CENTER_AXLE,
    NAV_TURNING
};
NavSubState navSub          = NAV_FOLLOW;
float       segStartDist    = 0.0f;
float       actionStartDist = 0.0f;
float       holdYawDeg      = 0.0f;
bool        latchL = false, latchR = false;
char        pendingTurn     = 'S';
uint16_t    actualStepIdx   = 0;

// Thread-safe sync between Core 0 (Dashboard) and Core 1 (Control)
portMUX_TYPE  syncMux    = portMUX_INITIALIZER_UNLOCKED;
BotCommand    pendingCmd = { CMD_NONE };
TelemetryData sharedTel  = {};

// Multi-Click Push Button Detector (GPIO 5)
bool     btnPrevRaw    = false;
uint32_t btnDebounceMs = 0;
uint32_t btnLastTapMs  = 0;
uint8_t  btnTapCount   = 0;

// Loop Timing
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

void dashboardBuildPathsJson(String &outJson) {
    outJson.reserve(2400);
    outJson = "{\"raw\":[";
    for (uint16_t i = 0; i < maze.rawCount; i++) {
        if (i > 0) outJson += ',';
        char buf[72];
        snprintf(buf, sizeof(buf), "{\"t\":\"%c\",\"h\":%d,\"d\":%.1f,\"x\":%d,\"y\":%d}",
                 maze.rawPath[i].turn, maze.rawPath[i].heading,
                 maze.rawPath[i].distMm, maze.rawPath[i].x, maze.rawPath[i].y);
        outJson += buf;
    }
    outJson += "],\"opt\":[";
    for (uint16_t i = 0; i < maze.optCount; i++) {
        if (i > 0) outJson += ',';
        char buf[72];
        snprintf(buf, sizeof(buf), "{\"t\":\"%c\",\"h\":%d,\"d\":%.1f,\"x\":%d,\"y\":%d}",
                 maze.optPath[i].turn, maze.optPath[i].heading,
                 maze.optPath[i].distMm, maze.optPath[i].x, maze.optPath[i].y);
        outJson += buf;
    }
    outJson += "]}";
}
#endif

// ==================== HELPERS & NVS ====================
void setStatus(const char *msg, bool err = false) {
    isError = err;
    strncpy(statusMsg, msg, sizeof(statusMsg) - 1);
    statusMsg[sizeof(statusMsg) - 1] = '\0';
}

void setLed(bool on) {
    ledState = on;
    digitalWrite(PIN_LED3, on ? HIGH : LOW);
}

void blinkErrorLed() {
    for (int i = 0; i < 6; i++) {
        digitalWrite(PIN_LED3, HIGH);
        delay(65);
        digitalWrite(PIN_LED3, LOW);
        delay(65);
    }
    digitalWrite(PIN_LED3, ledState ? HIGH : LOW);
}

void startTimer() {
    runStartMs   = millis();
    elapsedRunMs = 0;
    timerRunning = true;
}

void stopTimer() {
    if (timerRunning) {
        elapsedRunMs = millis() - runStartMs;
        timerRunning = false;
    }
}

void resetTimer() {
    elapsedRunMs = 0;
    timerRunning = false;
}

void loadGainsNVS() {
    prefs.begin("projectx_cfg", true);
    nvsSaved = prefs.getBool("saved", false);
    if (nvsSaved) {
        params.kp         = prefs.getFloat("kp",   DEFAULT_KP);
        params.ki         = prefs.getFloat("ki",   DEFAULT_KI);
        params.kd         = prefs.getFloat("kd",   DEFAULT_KD);
        params.explorePwm = prefs.getShort("exp",  DEFAULT_EXPLORE_PWM);
        params.sprintPwm  = prefs.getShort("spr",  DEFAULT_SPRINT_PWM);
        params.maxPwm     = prefs.getShort("max",  DEFAULT_MAX_PWM);
    }
    prefs.end();
    paramRev++;
}

void saveGainsNVS() {
    prefs.begin("projectx_cfg", false);
    prefs.putBool("saved", true);
    prefs.putFloat("kp",   params.kp);
    prefs.putFloat("ki",   params.ki);
    prefs.putFloat("kd",   params.kd);
    prefs.putShort("exp",  params.explorePwm);
    prefs.putShort("spr",  params.sprintPwm);
    prefs.putShort("max",  params.maxPwm);
    prefs.end();
    nvsSaved = true;
    paramRev++;
    setStatus("Gains saved to ESP32 Flash!");
}

void clearGainsNVS() {
    prefs.begin("projectx_cfg", false);
    prefs.clear();
    prefs.end();
    nvsSaved = false;
    params.kp         = DEFAULT_KP;
    params.ki         = DEFAULT_KI;
    params.kd         = DEFAULT_KD;
    params.explorePwm = DEFAULT_EXPLORE_PWM;
    params.sprintPwm  = DEFAULT_SPRINT_PWM;
    params.maxPwm     = DEFAULT_MAX_PWM;
    paramRev++;
    setStatus("Gains cleared! Code defaults active.");
}

void emergencyStop(const char *reason) {
    motors.stop();
    motors.resetPID();
    stopTimer();
    postCalibAction = POST_NONE;
    botState = STATE_ESTOP;
    setLed(false);
    setStatus(reason, true);
}

// ==================== ACTION LAUNCHERS ====================
void beginAutoCalib(PostCalibAction nextAction) {
    if (!sensors.imuFound) {
        setStatus("ERROR: LSM6DSO IMU not detected on I2C!", true);
        blinkErrorLed();
        return;
    }
    motors.stop();
    setLed(false);
    postCalibAction = nextAction;
    sensors.startImuCalibration();
    botState = STATE_CALIB_IMU;
    setStatus("Step 1/2: Calibrating IMU (Keep STILL)...");
}

void launchDryRunNow() {
    setLed(false);
    maze.startNewDryRun();
    pathRev++;
    sensors.resetEncoders();
    sensors.zeroYaw();
    motors.resetPID();

    navSub       = NAV_FOLLOW;
    segStartDist = 0.0f;
    latchL       = false;
    latchR       = false;

    startTimer();
    botState = STATE_DRY_RUN;
    setStatus(params.algoMode == ALGO_DIJKSTRA
                  ? "DRY RUN: Mapping Graph (Dijkstra)..."
                  : "DRY RUN: Exploring (LSRB)...");
}

void launchActualRunNow() {
    if (maze.optCount == 0) {
        setStatus("ERROR: No path stored in memory! Run Dry Run first.", true);
        blinkErrorLed();
        return;
    }
    setLed(false);
    sensors.resetEncoders();
    sensors.zeroYaw();
    motors.resetPID();

    actualStepIdx = 0;
    navSub        = NAV_FOLLOW;
    segStartDist  = 0.0f;
    latchL        = false;
    latchR        = false;

    startTimer();
    botState = STATE_ACTUAL_RUN;
    setStatus("ACTUAL RUN: Executing Shortest Path!");
}

void requestDryRun() {
    params.runMode = MODE_DRY;
    if (!sensors.imuCalibrated || !sensors.irCalibrated) {
        beginAutoCalib(POST_DRY_RUN);
    } else {
        launchDryRunNow();
    }
}

void requestActualRun() {
    params.runMode = MODE_ACTUAL;
    if (maze.optCount == 0) {
        setStatus("ERROR: No path in memory! Complete Dry Run first.", true);
        blinkErrorLed();
        return;
    }
    if (!sensors.imuCalibrated || !sensors.irCalibrated) {
        beginAutoCalib(POST_ACTUAL_RUN);
    } else {
        launchActualRunNow();
    }
}

// ==================== DASHBOARD COMMAND HANDLER ====================
void processCommand(const BotCommand &cmd) {
    switch (cmd.type) {
        case CMD_ESTOP:
            emergencyStop("EMERGENCY STOP!");
            break;

        case CMD_START:
            if (botState != STATE_IDLE && botState != STATE_FINISHED && botState != STATE_ESTOP) {
                emergencyStop("Stopped by START button");
            } else if (params.runMode == MODE_DRY) {
                requestDryRun();
            } else {
                requestActualRun();
            }
            break;

        case CMD_CALIB_BOTH:
            beginAutoCalib(POST_NONE);
            break;

        case CMD_OPTIMIZE:
            if (maze.rawCount == 0) {
                setStatus("ERROR: Nothing to optimize - run Dry Run first!", true);
            } else if (maze.optimizePath(params.algoMode)) {
                pathRev++;
                snprintf(statusMsg, sizeof(statusMsg), "Optimized (%s): %u -> %u steps (%.0f mm)",
                         params.algoMode == ALGO_DIJKSTRA ? "Dijkstra" : "LSRB",
                         maze.rawCount, maze.optCount, maze.optTotalMm);
                isError = false;
            } else {
                setStatus("ERROR: Path optimization failed!", true);
            }
            break;

        case CMD_RESET_PATH:
            maze.resetAll(true);
            resetTimer();
            pathRev++;
            setLed(false);
            setStatus("All paths (RAM + Flash) & timer cleared!");
            break;

        case CMD_RESET_TIMER:
            resetTimer();
            setStatus("Timer reset to 00:00.0");
            break;

        case CMD_SET_MODE:
            params.runMode = (cmd.iVal == MODE_ACTUAL) ? MODE_ACTUAL : MODE_DRY;
            if (params.runMode == MODE_ACTUAL && maze.optCount == 0) {
                setStatus("WARNING: No stored path in memory yet!", true);
            } else {
                setStatus(params.runMode == MODE_DRY ? "Mode: DRY RUN" : "Mode: ACTUAL RUN (Path Ready)");
            }
            break;

        case CMD_SET_PID_MODE:
            params.pidMode = (cmd.iVal == PID_CASCADE) ? PID_CASCADE : PID_NORMAL;
            maze.resetAll(true);
            resetTimer();
            pathRev++;
            setLed(false);
            setStatus(params.pidMode == PID_CASCADE
                          ? "Switched to CASCADE PID (Paths cleared)"
                          : "Switched to NORMAL PID (Paths cleared)");
            break;

        case CMD_SET_ALGO_MODE:
            params.algoMode = (cmd.iVal == ALGO_DIJKSTRA) ? ALGO_DIJKSTRA : ALGO_LSRB;
            maze.resetAll(true);
            resetTimer();
            pathRev++;
            setLed(false);
            setStatus(params.algoMode == ALGO_DIJKSTRA
                          ? "Switched to DIJKSTRA Graph (Paths cleared)"
                          : "Switched to LSRB Stack (Paths cleared)");
            break;

        case CMD_SET_PARAMS:
            params.kp         = cmd.params.kp;
            params.ki         = cmd.params.ki;
            params.kd         = cmd.params.kd;
            params.explorePwm = constrain(cmd.params.explorePwm, 60, 220);
            params.sprintPwm  = constrain(cmd.params.sprintPwm,  80, 255);
            params.maxPwm     = constrain(cmd.params.maxPwm,    100, 255);
            break;

        case CMD_SAVE_NVS:
            saveGainsNVS();
            break;

        case CMD_CLEAR_NVS:
            clearGainsNVS();
            break;

        case CMD_TOGGLE_LED:
            setLed(!ledState);
            break;

        default: break;
    }
}

// ==================== 360-DEG IR CALIBRATION ====================
void stepIrCalibrationState() {
    if (millis() - lastIrCalMs >= 30) {
        lastIrCalMs = millis();
        sensors.updateIMU();
        sensors.calibrateIrOnce();
        sensors.updateIMU();
        setLed((millis() / 120) % 2 == 0);
    }

    bool timedOut = false;
    if (motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, false, timedOut)) {
        motors.stop();
        sensors.finishIrCalibration();
        setLed(false);
        sensors.zeroYaw();

        if (timedOut) {
            postCalibAction = POST_NONE;
            botState = STATE_IDLE;
            setStatus("ERROR: IR 360 calibration timed out!", true);
            return;
        }

        if (postCalibAction == POST_DRY_RUN) {
            postCalibAction = POST_NONE;
            launchDryRunNow();
        } else if (postCalibAction == POST_ACTUAL_RUN) {
            postCalibAction = POST_NONE;
            launchActualRunNow();
        } else {
            botState = STATE_IDLE;
            setStatus("IMU + 360 IR Calibrated & Ready!");
        }
    }
}

// ==================== DRY RUN STATE MACHINE ====================
void stepDryRun(float dtSec) {
    if (millis() - runStartMs > 185000UL) {
        emergencyStop("Dry Run 180s time limit reached!");
        return;
    }

    bool leftSeen, rightSeen, centerSeen, allLine, allFloor;
    sensors.getLineFlags(params.lineMode, leftSeen, rightSeen, centerSeen, allLine, allFloor);
    float curDist = sensors.getAvgDistanceMM();
    float segDist = curDist - segStartDist;

    switch (navSub) {
        case NAV_FOLLOW: {
            if (segDist >= MIN_JUNCTION_DIST_MM && (leftSeen || rightSeen || allLine || allFloor)) {
                latchL = leftSeen || allLine;
                latchR = rightSeen || allLine;
                actionStartDist = curDist;
                holdYawDeg = sensors.yawDeg;
                navSub = NAV_INCH_VERIFY;
                motors.driveCreep(CREEP_PWM, holdYawDeg, sensors.yawDeg);
            } else {
                motors.stepFollowLine(sensors.irErr, dtSec, params.explorePwm,
                                      params, sensors.gyroZ_dps, sensors.velAvg_mms);
            }
            break;
        }

        case NAV_INCH_VERIFY: {
            if (leftSeen || allLine)  latchL = true;
            if (rightSeen || allLine) latchR = true;
            motors.driveCreep(CREEP_PWM, holdYawDeg, sensors.yawDeg);

            if ((curDist - actionStartDist) >= INCH_FORWARD_MM) {
                if (!latchL && !latchR && !centerSeen && allFloor) {
                    motors.stop();
                    float totalSeg = curDist - segStartDist;
                    pendingTurn = maze.decideAndRecord(totalSeg, false, false, false, false, params.algoMode);
                    pathRev++;
                    motors.startTurn(sensors.yawDeg, 180.0f, TURN_MAX_PWM, 4500, true);
                    navSub = NAV_TURNING;
                } else {
                    navSub = NAV_CENTER_AXLE;
                }
            }
            break;
        }

        case NAV_CENTER_AXLE: {
            float moved = curDist - actionStartDist;
            bool endBoxConfirmed = allLine && (moved >= END_ZONE_MM);

            // Creep to 35mm for normal junctions; if still solid white, keep creeping to 52mm to confirm End Box
            if (!endBoxConfirmed && (moved < WHEEL_CENTER_OFFSET_MM || (allLine && moved < END_ZONE_MM))) {
                motors.driveCreep(CREEP_PWM, holdYawDeg, sensors.yawDeg);
                break;
            }

            motors.stop();
            bool hasS = centerSeen || allLine;
            float totalSeg = curDist - segStartDist;

            if (endBoxConfirmed) {
                maze.decideAndRecord(totalSeg, latchL, hasS, latchR, true, params.algoMode);
                stopTimer();
                maze.optimizePath(params.algoMode);
                pathRev++;
                setLed(true); // Mandatory Red LED ON at End Box (5 pts)
                botState = STATE_FINISHED;
                snprintf(statusMsg, sizeof(statusMsg), "FINISH! Auto-Optimized: %u steps (%.1fs)",
                         maze.optCount, elapsedRunMs / 1000.0f);
                isError = false;
                return;
            }

            pendingTurn = maze.decideAndRecord(totalSeg, latchL, hasS, latchR, false, params.algoMode);
            pathRev++;

            if (pendingTurn == 'S') {
                segStartDist = curDist;
                motors.resetPID();
                navSub = NAV_FOLLOW;
            } else {
                float deg = MazeSolver::turnToAngleDeg(pendingTurn);
                motors.startTurn(sensors.yawDeg, deg, TURN_MAX_PWM, 4500, true);
                navSub = NAV_TURNING;
            }
            break;
        }

        case NAV_TURNING: {
            bool timedOut = false;
            if (motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, centerSeen, timedOut)) {
                segStartDist = sensors.getAvgDistanceMM();
                motors.resetPID();
                navSub = NAV_FOLLOW;
            }
            break;
        }
    }
}

// ==================== ACTUAL RUN (HIGH-SPEED SHORTEST PATH SPRINT) ====================
void stepActualRun(float dtSec) {
    if (actualStepIdx >= maze.optCount) {
        motors.stop();
        stopTimer();
        setLed(true);
        botState = STATE_FINISHED;
        return;
    }

    bool leftSeen, rightSeen, centerSeen, allLine, allFloor;
    sensors.getLineFlags(params.lineMode, leftSeen, rightSeen, centerSeen, allLine, allFloor);
    float curDist = sensors.getAvgDistanceMM();
    float segDist = curDist - segStartDist;

    const PathStep &step = maze.optPath[actualStepIdx];

    switch (navSub) {
        case NAV_FOLLOW: {
            float remDist = step.distMm - segDist;
            int16_t targetPwm = (remDist > SPRINT_BRAKE_MM && step.distMm > 180.0f)
                                    ? params.sprintPwm
                                    : params.explorePwm;

            float minTrigger = max(MIN_JUNCTION_DIST_MM, step.distMm * 0.65f);
            bool juncSeen = (leftSeen || rightSeen || allLine);

            if (segDist >= minTrigger && juncSeen) {
                actionStartDist = curDist;
                holdYawDeg      = sensors.yawDeg;
                pendingTurn     = step.turn;

                if (pendingTurn == 'S') {
                    actualStepIdx++;
                    segStartDist = curDist;
                } else {
                    navSub = NAV_CENTER_AXLE;
                }
            } else {
                motors.stepFollowLine(sensors.irErr, dtSec, targetPwm,
                                      params, sensors.gyroZ_dps, sensors.velAvg_mms);
            }
            break;
        }

        case NAV_CENTER_AXLE: {
            float targetOffset = (pendingTurn == 'E') ? END_ZONE_MM : WHEEL_CENTER_OFFSET_MM;
            if ((curDist - actionStartDist) < targetOffset) {
                motors.driveCreep(params.explorePwm, holdYawDeg, sensors.yawDeg);
                break;
            }

            motors.stop();
            if (pendingTurn == 'E') {
                stopTimer();
                setLed(true);
                botState = STATE_FINISHED;
                snprintf(statusMsg, sizeof(statusMsg), "ACTUAL RUN COMPLETE! Time: %.2fs",
                         elapsedRunMs / 1000.0f);
                isError = false;
                return;
            }

            float deg = MazeSolver::turnToAngleDeg(pendingTurn);
            motors.startTurn(sensors.yawDeg, deg, TURN_MAX_PWM, 4000, true);
            navSub = NAV_TURNING;
            break;
        }

        case NAV_TURNING: {
            bool timedOut = false;
            if (motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, centerSeen, timedOut)) {
                actualStepIdx++;
                segStartDist = sensors.getAvgDistanceMM();
                motors.resetPID();
                navSub = NAV_FOLLOW;
            }
            break;
        }

        default:
            navSub = NAV_FOLLOW;
            break;
    }
}

// ==================== MULTI-CLICK PUSH BUTTON HANDLER (GPIO 5) ====================
void pollPushButton() {
    bool raw = (digitalRead(PIN_KEY3) == LOW);
    uint32_t now = millis();

    if (raw && !btnPrevRaw && (now - btnDebounceMs > 45)) {
        btnDebounceMs = now;

        // 1 click while running = immediate E-Stop
        if (botState != STATE_IDLE && botState != STATE_FINISHED && botState != STATE_ESTOP) {
            btnTapCount = 0;
            emergencyStop("E-STOP via Push Button!");
            btnPrevRaw = raw;
            return;
        }

        btnTapCount++;
        btnLastTapMs = now;
    }
    btnPrevRaw = raw;

    if (btnTapCount > 0 && !raw && (now - btnLastTapMs >= 420)) {
        uint8_t clicks = btnTapCount;
        btnTapCount = 0;

        if (clicks == 1)      beginAutoCalib(POST_NONE); // 1x = Calib Both
        else if (clicks == 2) requestDryRun();           // 2x = Dry Run
        else if (clicks >= 3) requestActualRun();        // 3x = Actual Run
    }
}

// ==================== PUBLISH TELEMETRY TO CORE 0 ====================
void publishTelemetry() {
    float dL, dR, dAvg;
    int32_t eL, eR;
    sensors.getEncoders(eL, eR);
    sensors.getDistancesMM(dL, dR, dAvg);

    uint32_t tmr = timerRunning ? (millis() - runStartMs) : elapsedRunMs;

    portENTER_CRITICAL(&syncMux);
    sharedTel.state         = (uint8_t)botState;
    sharedTel.loopHz        = currentHz;
    sharedTel.irCalibrated  = sensors.irCalibrated;
    sharedTel.imuCalibrated = sensors.imuCalibrated;
    sharedTel.imuFound      = sensors.imuFound;
    sharedTel.nvsSaved      = nvsSaved;
    sharedTel.hasOptPath    = (maze.optCount > 0);
    sharedTel.ledOn         = ledState;
    sharedTel.isError       = isError;
    sharedTel.paramRev      = paramRev;
    sharedTel.pathRev       = pathRev;
    sharedTel.timerMs       = tmr;
    sharedTel.timerRunning  = timerRunning;
    sharedTel.rawCount      = maze.rawCount;
    sharedTel.optCount      = maze.optCount;
    sharedTel.optIndex      = actualStepIdx;
    sharedTel.rawTotalMm    = maze.rawTotalMm;
    sharedTel.optTotalMm    = maze.optTotalMm;
    sharedTel.segDistMm     = max(0.0f, dAvg - segStartDist);
    sharedTel.heading       = maze.curHeading;
    memcpy(sharedTel.irVal, sensors.irVal, sizeof(sharedTel.irVal));
    sharedTel.irPos         = sensors.irPos;
    sharedTel.irErr         = sensors.irErr;
    sharedTel.yawDeg        = sensors.yawDeg;
    sharedTel.gyroZ         = sensors.gyroZ_dps;
    sharedTel.encL          = eL;
    sharedTel.encR          = eR;
    sharedTel.distL         = dL;
    sharedTel.distR         = dR;
    sharedTel.velAvg        = sensors.velAvg_mms;
    sharedTel.pwmL          = motors.pwmL;
    sharedTel.pwmR          = motors.pwmR;
    sharedTel.pTerm         = motors.pTerm;
    sharedTel.iTerm         = motors.iTerm;
    sharedTel.dTerm         = motors.dTerm;
    sharedTel.params        = params;
    strncpy(sharedTel.statusMsg, statusMsg, sizeof(sharedTel.statusMsg));
    portEXIT_CRITICAL(&syncMux);
}

// ==================== SETUP & CORE 1 LOOP ====================
void setup() {
    Serial.begin(115200);
    pinMode(PIN_LED3, OUTPUT);
    pinMode(PIN_KEY3, INPUT_PULLUP);
    setLed(false);

    loadGainsNVS();
    motors.begin();
    sensors.begin();
    maze.resetAll(false);

    if (maze.loadOptimizedFromNVS()) {
        pathRev++;
        snprintf(statusMsg, sizeof(statusMsg), "Loaded saved path from Flash (%u steps)", maze.optCount);
    }

    #if ENABLE_DASHBOARD
        dashboardBegin();
    #else
        WiFi.mode(WIFI_OFF);
        btStop();
        Serial.println("COMPETITION MODE: Wi-Fi & BT OFF");
    #endif

    lastLoopUs = micros();
    lastHzMs   = millis();
}

void loop() {
    pollPushButton();

    BotCommand cmd = { CMD_NONE };
    portENTER_CRITICAL(&syncMux);
    if (pendingCmd.type != CMD_NONE) {
        cmd = pendingCmd;
        pendingCmd.type = CMD_NONE;
    }
    portEXIT_CRITICAL(&syncMux);
    if (cmd.type != CMD_NONE) processCommand(cmd);

    // Fixed-Rate 250 Hz Control Loop on Core 1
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

    sensors.updateVelocity();

    if (botState == STATE_CALIB_IMU) {
        setLed((millis() / 100) % 2 == 0);
        if (sensors.stepImuCalibration()) {
            setLed(false);
            sensors.resetIrCalibration();
            calibStartYaw = sensors.yawDeg;
            lastIrCalMs   = 0;
            motors.startTurn(calibStartYaw, IR_CALIB_TURN_DEG, IR_CALIB_TURN_PWM, IR_CALIB_TIMEOUT_MS, false);
            botState = STATE_CALIB_IR;
            setStatus("Step 2/2: Spinning 360 deg for IR Calib...");
        }
    } else if (botState == STATE_CALIB_IR) {
        sensors.updateIMU();
        stepIrCalibrationState();
    } else {
        sensors.updateIMU();
        sensors.updateIR(params.lineMode);

        if (botState == STATE_DRY_RUN) {
            stepDryRun(dtSec);
        } else if (botState == STATE_ACTUAL_RUN) {
            stepActualRun(dtSec);
        } else {
            motors.stop();
        }
    }

    if (millis() - lastTelMs >= 30) {
        lastTelMs = millis();
        publishTelemetry();
    }
}