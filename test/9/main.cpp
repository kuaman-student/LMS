// main.cpp
#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdarg.h>
#include "Config.h"
#include "Sensors.h"
#include "MotorControl.h"
#include "Maze.h"
#include "Dashboard.h"

// ==================== SHARED OBJECTS ====================
static Sensors      gSensors;
static MotorControl gMotors;
static MazeSolver   gMaze;
static Dashboard    gDash;

static BotState     gState = STATE_IDLE;
static BotParams    gParams = {
    DEFAULT_KP,
    DEFAULT_KI,
    DEFAULT_KD,
    DEFAULT_BASE_PWM,
    DEFAULT_MAX_PWM,
    DEFAULT_LINE_MODE
};
static SubsystemFlags gFlags = { true, true, true, true, true };
static bool         gNvsSaved = false;
static uint16_t     gParamRev = 1;
static uint16_t     gLogRev   = 1;
static uint16_t     gLoopHz   = 0;

static char gStatusMsg[56]   = "Ready";
static char gLastTestMsg[64] = "None";

// ==================== COMMAND QUEUE & TELEMETRY LOCK ====================
static BotCommand    gCmdQueue[CMD_QUEUE_LEN];
static volatile int  gCmdHead = 0;
static volatile int  gCmdTail = 0;
static portMUX_TYPE  gStateMux = portMUX_INITIALIZER_UNLOCKED;

// ==================== LOG RING BUFFER ====================
static char gLogRing[1600] = {0};
static size_t gLogLen = 0;

static void appendLog(const char *fmt, ...) {
    char line[128];
    va_list args;
    va_start(args, fmt);
    vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);

    Serial.println(line);

    portENTER_CRITICAL(&gStateMux);
    size_t addLen = strlen(line);
    if (addLen + 2 < sizeof(gLogRing)) {
        if (gLogLen + addLen + 2 >= sizeof(gLogRing)) {
            size_t drop = (gLogLen + addLen + 2) - sizeof(gLogRing) + 128;
            if (drop >= gLogLen) gLogLen = 0;
            else {
                memmove(gLogRing, gLogRing + drop, gLogLen - drop);
                gLogLen -= drop;
            }
        }
        memcpy(gLogRing + gLogLen, line, addLen);
        gLogLen += addLen;
        gLogRing[gLogLen++] = '\n';
        gLogRing[gLogLen] = '\0';
        gLogRev++;
    }
    portEXIT_CRITICAL(&gStateMux);
}

static void clearLogs() {
    portENTER_CRITICAL(&gStateMux);
    gLogLen = 0;
    gLogRing[0] = '\0';
    gLogRev++;
    portEXIT_CRITICAL(&gStateMux);
}

static void copyLogs(char *dst, size_t dstLen, uint16_t &outRev) {
    if (!dst || dstLen == 0) return;
    portENTER_CRITICAL(&gStateMux);
    size_t n = min(gLogLen, dstLen - 1);
    memcpy(dst, gLogRing, n);
    dst[n] = '\0';
    outRev = gLogRev;
    portEXIT_CRITICAL(&gStateMux);
}

static bool enqueueCmd(const BotCommand &cmd) {
    portENTER_CRITICAL(&gStateMux);
    int nextTail = (gCmdTail + 1) % CMD_QUEUE_LEN;
    if (nextTail == gCmdHead) {
        portEXIT_CRITICAL(&gStateMux);
        return false;
    }
    gCmdQueue[gCmdTail] = cmd;
    gCmdTail = nextTail;
    portEXIT_CRITICAL(&gStateMux);
    return true;
}

static bool dequeueCmd(BotCommand &out) {
    portENTER_CRITICAL(&gStateMux);
    if (gCmdHead == gCmdTail) {
        portEXIT_CRITICAL(&gStateMux);
        return false;
    }
    out = gCmdQueue[gCmdHead];
    gCmdHead = (gCmdHead + 1) % CMD_QUEUE_LEN;
    portEXIT_CRITICAL(&gStateMux);
    return true;
}

// ==================== JUNCTION & RECOVERY TRACKING ====================
struct JunctionCtx {
    bool     active         = false;
    bool     hasLeft        = false;
    bool     hasRight       = false;
    bool     hasStraight    = false;
    bool     isFinish       = false;
    char     chosenMove     = 'S';
    float    triggerDistMm  = 0.0f;
    float    axleTargetMm   = 0.0f;
    float    yawAtTrigger   = 0.0f;
    uint32_t waitStartMs    = 0;
    uint8_t  finishFrames   = 0;
    uint16_t juncCount      = 0;
    uint16_t juncFalseCount = 0;
    char     juncType[20]   = "NONE";
    char     juncMove[16]   = "-";
    char     juncPhase[28]  = "IDLE";
};

static JunctionCtx gJunc;
static uint8_t  gLeftDeb   = 0;
static uint8_t  gRightDeb  = 0;
static bool     gIgnoreJuncDistActive = false;
static float    gIgnoreUntilDistMm    = 0.0f;

static uint32_t gLineLostSinceMs = 0;
static bool     gLineLostActive  = false;
static uint32_t gDeadEndWaitMs   = 0;
static uint32_t gPostTurnMoveEndMs = 0;
static float    gPostTurnTargetYaw = 0.0f;

// Calibration state
static bool     gCalibImuPendingAfterIr = false;
static uint32_t gIrCalibEndMs = 0;
static float    gIrCalibStartYaw = 0.0f;

// Button state
static bool     gLastBtnRaw = HIGH;
static bool     gBtnStable  = HIGH;
static uint32_t gBtnDebMs   = 0;

static void setStatus(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    vsnprintf(gStatusMsg, sizeof(gStatusMsg), fmt, args);
    va_end(args);
}

static void setLastTest(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    vsnprintf(gLastTestMsg, sizeof(gLastTestMsg), fmt, args);
    va_end(args);
}

static void enterState(BotState next) {
    gState = next;
    if (next == STATE_ESTOP || next == STATE_IDLE) {
        gJunc.active = false;
        gLineLostActive = false;
        gPostTurnMoveEndMs = 0;
        gMotors.cancelTurn();
        gMotors.cancelDistanceMove();
        gMotors.cancelCenterSearch();
        if (next == STATE_ESTOP) gMotors.stop();
        else gMotors.brake();
    }
}

// ==================== NVS PERSISTENCE ====================
static void loadParamsFromNVS() {
    Preferences p;
    p.begin("lms_cfg", true);
    gNvsSaved      = p.getBool("saved", false);
    gParams.kp     = p.getFloat("kp", DEFAULT_KP);
    gParams.ki     = p.getFloat("ki", DEFAULT_KI);
    gParams.kd     = p.getFloat("kd", DEFAULT_KD);
    gParams.basePwm = (int16_t)p.getShort("basePwm", DEFAULT_BASE_PWM);
    gParams.maxPwm  = (int16_t)p.getShort("maxPwm", DEFAULT_MAX_PWM);
    gParams.lineMode = p.getUChar("lineMode", DEFAULT_LINE_MODE);
    p.end();

    gMaze.loadSolvedFromNVS();
    gParamRev++;
}

static void saveParamsToNVS() {
    Preferences p;
    p.begin("lms_cfg", false);
    p.putBool("saved", true);
    p.putFloat("kp", gParams.kp);
    p.putFloat("ki", gParams.ki);
    p.putFloat("kd", gParams.kd);
    p.putShort("basePwm", gParams.basePwm);
    p.putShort("maxPwm", gParams.maxPwm);
    p.putUChar("lineMode", gParams.lineMode);
    p.end();

    gMaze.saveSolvedToNVS();
    gNvsSaved = true;
    setStatus("Saved to NVS");
    appendLog("NVS saved (kp=%.3f kd=%.3f base=%d)", gParams.kp, gParams.kd, gParams.basePwm);
}

static void resetDefaultParams() {
    gParams.kp = DEFAULT_KP;
    gParams.ki = DEFAULT_KI;
    gParams.kd = DEFAULT_KD;
    gParams.basePwm = DEFAULT_BASE_PWM;
    gParams.maxPwm = DEFAULT_MAX_PWM;
    gParams.lineMode = DEFAULT_LINE_MODE;
    gParamRev++;
    setStatus("Reset PID to defaults");
}

static void clearNVS() {
    Preferences p;
    p.begin("lms_cfg", false);
    p.clear();
    p.end();
    gMaze.clear(true);
    gNvsSaved = false;
    resetDefaultParams();
    setStatus("NVS & Maze cleared");
    appendLog("NVS and maze flash cleared");
}

// ==================== TELEMETRY SNAPSHOT ====================
static void copyTelemetry(TelemetryData &out) {
    float dL = 0.0f, dR = 0.0f, dAvg = 0.0f;
    int32_t eL = 0, eR = 0;
    gSensors.getEncoders(eL, eR);
    gSensors.getDistancesMM(dL, dR, dAvg);

    float advMm = 0.0f;
    if (gJunc.active) advMm = max(0.0f, dAvg - gJunc.triggerDistMm);

    portENTER_CRITICAL(&gStateMux);
    out.state         = (uint8_t)gState;
    out.loopHz        = gLoopHz;
    out.irCalibrated  = gSensors.irCalibrated;
    out.imuCalibrated = gSensors.imuCalibrated;
    out.imuFound      = gSensors.imuFound;
    out.nvsSaved      = gNvsSaved;
    out.lineDetected  = gSensors.lineDetected;
    out.paramRev      = gParamRev;
    out.logRev        = gLogRev;

    for (int i = 0; i < IR_SENSOR_COUNT; i++) out.irVal[i] = gSensors.irVal[i];
    gSensors.copyIrMinMax(out.irMin, out.irMax);

    out.irPos         = gSensors.irPos;
    out.irErr         = gSensors.irErr;
    out.yawDeg        = gSensors.yawDeg;
    out.gyroZ         = gSensors.gyroZ_dps;
    out.encL          = eL;
    out.encR          = eR;
    out.distL         = dL;
    out.distR         = dR;
    out.distAvg       = dAvg;
    out.velL          = gSensors.velL_mms;
    out.velR          = gSensors.velR_mms;
    out.velAvg        = gSensors.velAvg_mms;
    out.pwmL          = gMotors.lastPwmL;
    out.pwmR          = gMotors.lastPwmR;
    out.pTerm         = gMotors.lastP;
    out.iTerm         = gMotors.lastI;
    out.dTerm         = gMotors.lastD;
    out.flags         = gFlags;
    out.params        = gParams;

    strncpy(out.statusMsg, gStatusMsg, sizeof(out.statusMsg) - 1);
    out.statusMsg[sizeof(out.statusMsg) - 1] = '\0';
    strncpy(out.lastTestMsg, gLastTestMsg, sizeof(out.lastTestMsg) - 1);
    out.lastTestMsg[sizeof(out.lastTestMsg) - 1] = '\0';

    strncpy(out.juncType, gJunc.juncType, sizeof(out.juncType) - 1);
    out.juncType[sizeof(out.juncType) - 1] = '\0';
    char mvBuf[16];
    snprintf(mvBuf, sizeof(mvBuf), "%c", gJunc.chosenMove);
    strncpy(out.juncMove, gJunc.active || gJunc.juncCount > 0 ? mvBuf : "-", sizeof(out.juncMove) - 1);
    out.juncMove[sizeof(out.juncMove) - 1] = '\0';
    strncpy(out.juncPhase, gJunc.juncPhase, sizeof(out.juncPhase) - 1);
    out.juncPhase[sizeof(out.juncPhase) - 1] = '\0';

    out.juncRaw        = (uint8_t)((gJunc.hasLeft ? 4 : 0) | (gJunc.hasStraight ? 2 : 0) | (gJunc.hasRight ? 1 : 0));
    out.juncConf       = gJunc.active ? 100 : (gJunc.juncCount > 0 ? 95 : 0);
    out.juncAdvMm      = advMm;
    out.juncCount      = gJunc.juncCount;
    out.juncFalseCount = gJunc.juncFalseCount;

    out.mazeMode       = (uint8_t)gMaze.mode;
    out.pathLen        = gMaze.solvedLen;
    out.replayIdx      = gMaze.replayIdx;
    strncpy(out.pathRaw, gMaze.rawPath, sizeof(out.pathRaw) - 1);
    out.pathRaw[sizeof(out.pathRaw) - 1] = '\0';
    strncpy(out.pathSolved, gMaze.solvedPath, sizeof(out.pathSolved) - 1);
    out.pathSolved[sizeof(out.pathSolved) - 1] = '\0';
    portEXIT_CRITICAL(&gStateMux);
}

// ==================== JUNCTION DETECTION & EXECUTION ====================
static void classifyJunctionLabel() {
    if (gJunc.isFinish) {
        strlcpy(gJunc.juncType, "FINISH", sizeof(gJunc.juncType));
        return;
    }
    if (gJunc.hasLeft && gJunc.hasStraight && gJunc.hasRight) {
        strlcpy(gJunc.juncType, "CROSS", sizeof(gJunc.juncType));
    } else if (gJunc.hasLeft && gJunc.hasRight) {
        strlcpy(gJunc.juncType, "T_JUNC", sizeof(gJunc.juncType));
    } else if (gJunc.hasLeft && gJunc.hasStraight) {
        strlcpy(gJunc.juncType, "LEFT_STR", sizeof(gJunc.juncType));
    } else if (gJunc.hasRight && gJunc.hasStraight) {
        strlcpy(gJunc.juncType, "RIGHT_STR", sizeof(gJunc.juncType));
    } else if (gJunc.hasLeft) {
        strlcpy(gJunc.juncType, "LEFT", sizeof(gJunc.juncType));
    } else if (gJunc.hasRight) {
        strlcpy(gJunc.juncType, "RIGHT", sizeof(gJunc.juncType));
    } else if (gJunc.hasStraight) {
        strlcpy(gJunc.juncType, "STRAIGHT", sizeof(gJunc.juncType));
    } else {
        strlcpy(gJunc.juncType, "DEAD_END", sizeof(gJunc.juncType));
    }
}

static void triggerJunction(bool leftSide, bool rightSide, float dAvg) {
    gJunc.active        = true;
    gJunc.hasLeft       = leftSide;
    gJunc.hasRight      = rightSide;
    gJunc.hasStraight   = false;
    gJunc.isFinish      = false;
    gJunc.chosenMove    = '?';
    gJunc.triggerDistMm = dAvg;
    gJunc.axleTargetMm  = dAvg + SENSOR_TO_AXLE_MM;
    gJunc.yawAtTrigger  = gSensors.yawDeg;
    gJunc.finishFrames  = 0;
    gJunc.juncCount++;
    strlcpy(gJunc.juncPhase, "SIDE_CAPTURE", sizeof(gJunc.juncPhase));

    gMotors.startDistanceMove(SENSOR_TO_AXLE_MM, dAvg, true, gSensors.yawDeg);
    enterState(STATE_JUNC_ADVANCE);
    setStatus("Junc #%u adv %.0fmm", gJunc.juncCount, SENSOR_TO_AXLE_MM);
}

static void pollSideJunctionTrigger(float dAvg) {
    if (gIgnoreJuncDistActive) {
        if (dAvg >= gIgnoreUntilDistMm) gIgnoreJuncDistActive = false;
        else { gLeftDeb = 0; gRightDeb = 0; return; }
    }

    uint8_t lm = gParams.lineMode;
    bool leftOuter  = gSensors.isSensorOnLine(0, lm) || gSensors.isSensorOnLine(1, lm);
    bool rightOuter = gSensors.isSensorOnLine(6, lm) || gSensors.isSensorOnLine(7, lm);
    int totalOn     = gSensors.countSensorsOnLine(lm);

    // Ignore full-bar finish/wide smear before debounce confirms side branch
    if (totalOn >= 7) {
        gLeftDeb = 0;
        gRightDeb = 0;
        return;
    }

    gLeftDeb  = leftOuter  ? (uint8_t)min<int>(255, gLeftDeb + 1)  : 0;
    gRightDeb = rightOuter ? (uint8_t)min<int>(255, gRightDeb + 1) : 0;

    if (gLeftDeb >= JUNCTION_DEBOUNCE_COUNT || gRightDeb >= JUNCTION_DEBOUNCE_COUNT) {
        bool lTrig = (gLeftDeb >= JUNCTION_DEBOUNCE_COUNT);
        bool rTrig = (gRightDeb >= JUNCTION_DEBOUNCE_COUNT);
        gLeftDeb = 0;
        gRightDeb = 0;
        triggerJunction(lTrig, rTrig, dAvg);
    }
}

static void sampleJunctionDuringAdvance(float dAvg) {
    float adv = dAvg - gJunc.triggerDistMm;
    uint8_t lm = gParams.lineMode;

    // Capture both sides early in case one side entered slightly later
    if (adv <= JUNCTION_SIDE_CAPTURE_MM) {
        if (gSensors.isSensorOnLine(0, lm) || gSensors.isSensorOnLine(1, lm)) gJunc.hasLeft  = true;
        if (gSensors.isSensorOnLine(6, lm) || gSensors.isSensorOnLine(7, lm)) gJunc.hasRight = true;
    }

    // Check straight branch and finish box once sensor bar has cleared cross-line
    if (adv >= JUNCTION_STRAIGHT_MIN_MM && adv <= JUNCTION_STRAIGHT_MAX_MM) {
        strlcpy(gJunc.juncPhase, "STRAIGHT_SCAN", sizeof(gJunc.juncPhase));
        int onCnt = gSensors.countSensorsOnLine(lm);
        if (onCnt >= 7) {
            gJunc.finishFrames++;
            if (gJunc.finishFrames >= FINISH_CONFIRM_FRAMES) {
                gJunc.isFinish = true;
            }
        } else {
            gJunc.finishFrames = 0;
        }

        bool midLine = gSensors.isSensorOnLine(2, lm) ||
                       gSensors.isSensorOnLine(3, lm) ||
                       gSensors.isSensorOnLine(4, lm) ||
                       gSensors.isSensorOnLine(5, lm);
        if (midLine) {
            gJunc.hasStraight = true;
        }
    }
}

static void executeJunctionDecision() {
    classifyJunctionLabel();
    char mv = gMaze.chooseNextMove(gJunc.hasLeft, gJunc.hasStraight, gJunc.hasRight, gJunc.isFinish);
    gJunc.chosenMove = mv;

    appendLog("J#%u %s (L=%d S=%d R=%d) -> %c",
              gJunc.juncCount, gJunc.juncType,
              gJunc.hasLeft ? 1 : 0, gJunc.hasStraight ? 1 : 0, gJunc.hasRight ? 1 : 0, mv);

    if (mv == 'E') {
        gMaze.saveSolvedToNVS();
        gJunc.active = false;
        strlcpy(gJunc.juncPhase, "FINISHED", sizeof(gJunc.juncPhase));
        setStatus("FINISH reached! Solved: %s", gMaze.solvedPath);
        enterState(STATE_IDLE);
        return;
    }

    if (gMaze.mode == MAZE_MODE_EXPLORE) {
        gMaze.recordMove(mv);
    }

    float dL, dR, dAvg;
    gSensors.getDistancesMM(dL, dR, dAvg);
    gIgnoreJuncDistActive = true;
    gIgnoreUntilDistMm    = dAvg + JUNCTION_IGNORE_MM;

    if (mv == 'S') {
        gJunc.active = false;
        strlcpy(gJunc.juncPhase, "STRAIGHT_GO", sizeof(gJunc.juncPhase));
        gMotors.resetPid();
        setStatus("Move S -> PID_RUN");
        enterState(STATE_PID_RUN);
        return;
    }

    float turnDeg = 0.0f;
    if (mv == 'L')      turnDeg = -90.0f;
    else if (mv == 'R') turnDeg =  90.0f;
    else if (mv == 'B') turnDeg = 180.0f;

    strlcpy(gJunc.juncPhase, "TURNING", sizeof(gJunc.juncPhase));
    gMotors.startTurn(turnDeg, gSensors.yawDeg);
    setStatus("Move %c (%.0f deg)", mv, turnDeg);
    enterState(STATE_JUNC_TURN);
}

// ==================== COMMAND DISPATCH ====================
static bool canRunMotion() {
    if (!gFlags.motorOn) {
        setStatus("Motor power is OFF");
        return false;
    }
    if (REQUIRE_CALIB_FOR_RUN && !gSensors.irCalibrated) {
        setStatus("Calibrate IR first!");
        return false;
    }
    return true;
}

static void handleCommand(const BotCommand &cmd) {
    switch (cmd.type) {
        case CMD_ESTOP:
            gCalibImuPendingAfterIr = false;
            setStatus("ESTOP");
            appendLog("ESTOP triggered");
            enterState(STATE_ESTOP);
            break;

        case CMD_RUN_PID:
            if (!canRunMotion()) break;
            gLineLostActive = false;
            gPostTurnMoveEndMs = 0;
            gMotors.resetPid();
            strlcpy(gJunc.juncPhase, "RUNNING", sizeof(gJunc.juncPhase));
            setStatus("PID Run (%s)", gMaze.mode == MAZE_MODE_REPLAY ? "REPLAY" : "EXPLORE");
            enterState(STATE_PID_RUN);
            break;

        case CMD_CENTER_LINE:
            if (!gFlags.motorOn) { setStatus("Motor power OFF"); break; }
            gMotors.startCenterSearch(POST_TURN_SEARCH_SPAN_DEG, gSensors.yawDeg, -1);
            setStatus("Centering line");
            enterState(STATE_CENTER_LINE);
            break;

        case CMD_CALIB_IMU:
            if (!gSensors.imuFound) { setStatus("IMU not found"); break; }
            gSensors.setImuEnabled(true);
            gSensors.startImuCalibration();
            setStatus("Calibrating IMU (keep still)...");
            enterState(STATE_CALIB_IMU);
            break;

        case CMD_CALIB_IR: {
            if (!gFlags.motorOn) { setStatus("Motor power OFF"); break; }
            gSensors.setIrEnabled(true);
            gSensors.resetIrCalibration();
            gIrCalibStartYaw = gSensors.yawDeg;
            gIrCalibEndMs    = millis() + IR_CALIB_TIMEOUT_MS;
            float dir = (IR_CALIB_TURN_DEG >= 0.0f) ? 1.0f : -1.0f;
            int16_t pwm = 95;
            gMotors.setRawMotors((int16_t)(dir * pwm), (int16_t)(-dir * pwm), false);
            setStatus("Calibrating IR...");
            enterState(STATE_CALIB_IR);
            break;
        }

        case CMD_CALIB_BOTH:
            if (!gFlags.motorOn) { setStatus("Motor power OFF"); break; }
            gCalibImuPendingAfterIr = gSensors.imuFound;
            gSensors.setIrEnabled(true);
            gSensors.resetIrCalibration();
            gIrCalibStartYaw = gSensors.yawDeg;
            gIrCalibEndMs    = millis() + IR_CALIB_TIMEOUT_MS;
            gMotors.setRawMotors(95, -95, false);
            setStatus("Calibrating IR then IMU...");
            enterState(STATE_CALIB_IR);
            break;

        case CMD_ZERO_YAW:
            gSensors.zeroYaw();
            setStatus("Yaw zeroed");
            break;

        case CMD_ZERO_ENC:
            gSensors.resetEncoders();
            setStatus("Encoders zeroed");
            break;

        case CMD_TURN:
            if (!gFlags.motorOn) { setStatus("Motor power OFF"); break; }
            if (!gSensors.imuFound || !gSensors.imuCalibrated) {
                setStatus("Calibrate IMU for turn");
                break;
            }
            gMotors.startTurn(cmd.value, gSensors.yawDeg);
            setLastTest("Turn %.1f deg", cmd.value);
            setStatus("Turn %.1f deg", cmd.value);
            enterState(STATE_TURN_TEST);
            break;

        case CMD_DIST: {
            if (!gFlags.motorOn) { setStatus("Motor power OFF"); break; }
            float dL, dR, dAvg;
            gSensors.getDistancesMM(dL, dR, dAvg);
            gMotors.startDistanceMove(cmd.value, dAvg, gSensors.imuCalibrated, gSensors.yawDeg);
            setLastTest("Dist %.1f mm", cmd.value);
            setStatus("Move %.1f mm", cmd.value);
            enterState(STATE_DIST_TEST);
            break;
        }

        case CMD_SET_PARAMS:
            gParams.kp       = constrain(cmd.params.kp, 0.0f, 1.0f);
            gParams.ki       = constrain(cmd.params.ki, 0.0f, 1.0f);
            gParams.kd       = constrain(cmd.params.kd, 0.0f, 2.0f);
            gParams.basePwm  = (int16_t)constrain((int)cmd.params.basePwm, 0, 255);
            gParams.maxPwm   = (int16_t)constrain((int)cmd.params.maxPwm, 40, 255);
            gParams.lineMode = (cmd.params.lineMode == 1) ? TRACK_LINE_BLACK : TRACK_LINE_WHITE;
            gParamRev++;
            setStatus("PID updated (kp=%.3f kd=%.3f)", gParams.kp, gParams.kd);
            break;

        case CMD_SET_FLAGS:
            gFlags = cmd.flags;
            gSensors.setIrEnabled(gFlags.irOn);
            gSensors.setImuEnabled(gFlags.imuOn);
            gSensors.setEncEnabled(gFlags.encOn);
            gMotors.setMotorEnabled(gFlags.motorOn);
            digitalWrite(PIN_LED3, gFlags.ledOn ? HIGH : LOW);
            setStatus("Flags updated");
            break;

        case CMD_SAVE_NVS:
            saveParamsToNVS();
            break;

        case CMD_RESET_NVS:
            resetDefaultParams();
            break;

        case CMD_CLEAR_NVS:
            clearNVS();
            break;

        case CMD_SET_MAZE_MODE: {
            MazeRunMode m = ((int)lroundf(cmd.value) == 1) ? MAZE_MODE_REPLAY : MAZE_MODE_EXPLORE;
            if (m == MAZE_MODE_REPLAY && gMaze.solvedLen == 0) {
                gMaze.loadSolvedFromNVS();
            }
            gMaze.setMode(m);
            setStatus("Maze mode: %s", m == MAZE_MODE_REPLAY ? "REPLAY" : "EXPLORE");
            appendLog("Maze mode -> %s (len=%u)", m == MAZE_MODE_REPLAY ? "REPLAY" : "EXPLORE", gMaze.solvedLen);
            break;
        }

        case CMD_CLEAR_PATH: {
            bool wipeFlash = ((int)lroundf(cmd.value) != 0);
            gMaze.clear(wipeFlash);
            gJunc.juncCount = 0;
            gJunc.juncFalseCount = 0;
            strlcpy(gJunc.juncType, "NONE", sizeof(gJunc.juncType));
            strlcpy(gJunc.juncPhase, "CLEARED", sizeof(gJunc.juncPhase));
            setStatus(wipeFlash ? "Path & flash wiped" : "Path cleared");
            appendLog("Maze path cleared (flash=%d)", wipeFlash ? 1 : 0);
            break;
        }

        default:
            break;
    }
}

// ==================== PHYSICAL BUTTON (KEY3) ====================
static void pollPushButton() {
    bool raw = digitalRead(PIN_KEY3);
    uint32_t now = millis();
    if (raw != gLastBtnRaw) {
        gLastBtnRaw = raw;
        gBtnDebMs = now;
    }
    if ((now - gBtnDebMs) > 35 && raw != gBtnStable) {
        gBtnStable = raw;
        if (gBtnStable == LOW) {
            BotCommand cmd;
            memset(&cmd, 0, sizeof(cmd));
            if (gState == STATE_PID_RUN || gState == STATE_JUNC_ADVANCE ||
                gState == STATE_JUNC_WAIT || gState == STATE_JUNC_TURN ||
                gState == STATE_PID_RECOVER_TURN || gState == STATE_PID_RECOVER_MOVE) {
                cmd.type = CMD_ESTOP;
            } else {
                cmd.type = CMD_RUN_PID;
            }
            enqueueCmd(cmd);
        }
    }
}

// ==================== CONTROL LOOP (250 Hz) ====================
static void stepControlLoop(float dtSec) {
    gSensors.updateIR(gParams.lineMode);
    gSensors.updateIMU();
    gSensors.updateVelocity();

    float dL = 0.0f, dR = 0.0f, dAvg = 0.0f;
    gSensors.getDistancesMM(dL, dR, dAvg);

    switch (gState) {
        case STATE_IDLE:
        case STATE_ESTOP:
            gMotors.setRawMotors(0, 0, gState == STATE_IDLE);
            break;

        case STATE_CALIB_IMU: {
            int spread = 0;
            if (gSensors.stepImuCalibration(spread)) {
                gMotors.stop();
                setLastTest("IMU cal spread=%d", spread);
                setStatus("IMU calibrated (spread=%d)", spread);
                appendLog("IMU calibrated, spread=%d", spread);
                enterState(STATE_IDLE);
            }
            break;
        }

        case STATE_CALIB_IR: {
            gSensors.calibrateIrOnce();
            bool angleDone = false;
            if (gSensors.imuFound && gSensors.imuCalibrated) {
                angleDone = fabsf(gSensors.yawDeg - gIrCalibStartYaw) >= fabsf(IR_CALIB_TURN_DEG);
            }
            if (angleDone || millis() >= gIrCalibEndMs) {
                gMotors.brake();
                uint8_t bad = gSensors.finishIrCalibration();
                setLastTest("IR cal ok=%d bad=0x%02X", gSensors.irCalibrated ? 1 : 0, bad);
                appendLog("IR cal done (cal=%d, bad=0x%02X)", gSensors.irCalibrated ? 1 : 0, bad);

                if (gCalibImuPendingAfterIr && gSensors.imuFound) {
                    gCalibImuPendingAfterIr = false;
                    gSensors.startImuCalibration();
                    setStatus("Calibrating IMU...");
                    enterState(STATE_CALIB_IMU);
                } else {
                    gCalibImuPendingAfterIr = false;
                    setStatus(gSensors.irCalibrated ? "IR calibrated" : "IR cal low contrast");
                    enterState(STATE_IDLE);
                }
            }
            break;
        }

        case STATE_PID_RUN: {
            pollSideJunctionTrigger(dAvg);
            if (gState != STATE_PID_RUN) break;

            if (!gSensors.lineDetected) {
                if (!gLineLostActive) {
                    gLineLostActive = true;
                    gLineLostSinceMs = millis();
                } else if (millis() - gLineLostSinceMs >= LINE_LOST_RELOCK_MS) {
                    gLineLostActive = false;
                    gMotors.brake();
                    gDeadEndWaitMs = millis();
                    strlcpy(gJunc.juncType, "DEAD_END", sizeof(gJunc.juncType));
                    strlcpy(gJunc.juncPhase, "DEAD_END_WAIT", sizeof(gJunc.juncPhase));
                    gJunc.chosenMove = 'B';
                    gJunc.active = true;
                    gJunc.waitStartMs = millis();
                    enterState(STATE_JUNC_WAIT);
                    setStatus("Line lost -> Dead-end check");
                    break;
                }
            } else {
                gLineLostActive = false;
            }

            gMotors.stepLinePID(gSensors.irErr, gSensors.lineDetected, gSensors.irInvalidMask, gParams, dtSec);
            break;
        }

        case STATE_JUNC_ADVANCE: {
            sampleJunctionDuringAdvance(dAvg);
            bool done = false;
            bool ok = gMotors.stepDistanceMove(gSensors, done);
            if (!ok || done) {
                gMotors.brake();
                gJunc.waitStartMs = millis();
                strlcpy(gJunc.juncPhase, "AXLE_WAIT", sizeof(gJunc.juncPhase));
                enterState(STATE_JUNC_WAIT);
            }
            break;
        }

        case STATE_JUNC_WAIT: {
            gMotors.brake();
            if (millis() - gJunc.waitStartMs >= JUNCTION_WAIT_MS) {
                if (gJunc.chosenMove == 'B' && !gJunc.hasLeft && !gJunc.hasRight && !gJunc.hasStraight) {
                    // Dead-end confirmed: record 'B' in Explore mode and 180-turn
                    if (gMaze.mode == MAZE_MODE_EXPLORE) {
                        gMaze.recordMove('B');
                    }
                    gIgnoreJuncDistActive = true;
                    gIgnoreUntilDistMm    = dAvg + JUNCTION_IGNORE_MM;
                    gJunc.active = false;
                    gMotors.startTurn(180.0f, gSensors.yawDeg);
                    strlcpy(gJunc.juncPhase, "DEAD_END_180", sizeof(gJunc.juncPhase));
                    appendLog("Dead-end -> 180 deg");
                    enterState(STATE_JUNC_TURN);
                } else {
                    executeJunctionDecision();
                }
            }
            break;
        }

        case STATE_JUNC_TURN: {
            bool done = false;
            bool ok = gMotors.stepTurn(gSensors, done);
            if (!ok || done) {
                gMotors.brake();
                gPostTurnTargetYaw = gSensors.yawDeg;
                gPostTurnMoveEndMs = millis() + POST_TURN_SEARCH_MS;
                strlcpy(gJunc.juncPhase, "POST_TURN_LOCK", sizeof(gJunc.juncPhase));
                enterState(STATE_PID_RECOVER_MOVE);
            }
            break;
        }

        case STATE_PID_RECOVER_MOVE: {
            if (gSensors.lineDetected && abs(gSensors.irErr) <= CENTER_ERR_TOL) {
                gPostTurnMoveEndMs = 0;
                gMotors.resetPid();
                strlcpy(gJunc.juncPhase, "RUNNING", sizeof(gJunc.juncPhase));
                enterState(STATE_PID_RUN);
                break;
            }
            if (millis() >= gPostTurnMoveEndMs) {
                gMotors.startCenterSearch(POST_TURN_SEARCH_SPAN_DEG, gSensors.yawDeg, -1);
                enterState(STATE_PID_RECOVER_TURN);
                break;
            }
            float yawErr = gPostTurnTargetYaw - gSensors.yawDeg;
            int16_t corr = (int16_t)constrain((int)lroundf(yawErr * 2.0f), -25, 25);
            int16_t base = (int16_t)min<int16_t>(gParams.basePwm, 95);
            gMotors.setRawMotors((int16_t)(base + corr), (int16_t)(base - corr), false);
            break;
        }

        case STATE_PID_RECOVER_TURN: {
            bool found = false;
            bool active = gMotors.stepCenterSearch(gSensors, found);
            if (found) {
                gMotors.resetPid();
                strlcpy(gJunc.juncPhase, "RUNNING", sizeof(gJunc.juncPhase));
                enterState(STATE_PID_RUN);
            } else if (!active) {
                setStatus("Line relock timeout -> IDLE");
                enterState(STATE_IDLE);
            }
            break;
        }

        case STATE_CENTER_LINE: {
            bool found = false;
            bool active = gMotors.stepCenterSearch(gSensors, found);
            if (found) {
                setStatus("Line centered");
                enterState(STATE_IDLE);
            } else if (!active) {
                setStatus("Center search timeout");
                enterState(STATE_IDLE);
            }
            break;
        }

        case STATE_TURN_TEST: {
            bool done = false;
            bool ok = gMotors.stepTurn(gSensors, done);
            if (!ok || done) {
                setStatus(ok ? "Turn complete" : "Turn aborted");
                enterState(STATE_IDLE);
            }
            break;
        }

        case STATE_DIST_TEST: {
            bool done = false;
            bool ok = gMotors.stepDistanceMove(gSensors, done);
            if (!ok || done) {
                setStatus(ok ? "Distance complete" : "Distance aborted");
                enterState(STATE_IDLE);
            }
            break;
        }
    }
}

// ==================== SETUP & LOOP ====================
void setup() {
    Serial.begin(115200);
    pinMode(PIN_LED3, OUTPUT);
    pinMode(PIN_KEY3, INPUT_PULLUP);
    digitalWrite(PIN_LED3, HIGH);

    loadParamsFromNVS();
    gSensors.begin();
    gMotors.begin();
    gDash.begin(enqueueCmd, copyTelemetry, copyLogs, clearLogs);

    appendLog("LMS booted (IMU=%s, IRcal=%d)", gSensors.imuFound ? "YES" : "NO", gSensors.irCalibrated ? 1 : 0);
    setStatus("Ready (%s)", gDash.getApIpString().c_str());
}

void loop() {
    static uint32_t lastTickUs = micros();
    static uint32_t hzWindowMs = millis();
    static uint16_t hzCount    = 0;

    pollPushButton();

    BotCommand cmd;
    while (dequeueCmd(cmd)) {
        handleCommand(cmd);
    }

    uint32_t nowUs = micros();
    if ((uint32_t)(nowUs - lastTickUs) >= CONTROL_DT_US) {
        float dtSec = (nowUs - lastTickUs) * 1e-6f;
        lastTickUs = nowUs;
        if (dtSec <= 0.0f || dtSec > 0.1f) dtSec = 0.004f;

        stepControlLoop(dtSec);
        hzCount++;
    }

    uint32_t nowMs = millis();
    if (nowMs - hzWindowMs >= 500) {
        gLoopHz = (uint16_t)((hzCount * 1000UL) / max<uint32_t>(1, nowMs - hzWindowMs));
        hzCount = 0;
        hzWindowMs = nowMs;
    }

    yield();
}