#include <Arduino.h>
#include <Preferences.h>
#include <stdarg.h>
#include <math.h>
#include "Config.h"
#include "Sensors.h"
#include "MotorControl.h"
#include "Maze.h"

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

// ==================== CALIBRATION, RECOVERY & JUNCTION STATE ====================
bool     chainIrAfterImu       = false;
float    sweepBaseYaw          = 0.0f;
uint32_t lastIrCalSampleMs     = 0;

bool     runPidAfterCenter     = false;
bool     ignoreJuncAfterCenter = false;
uint32_t pidLineLostMs         = 0;
uint32_t recoverWaitStartMs    = 0;
bool     recoverTurnStarted    = false;
uint32_t recoverMoveStartMs    = 0;
float    recoverHoldYaw        = 0.0f;

// Junction detection & LSRB execution state
uint8_t  juncConfirmCount      = 0;
bool     juncCandL             = false;
bool     juncCandR             = false;
bool     juncHasLeft           = false;
bool     juncHasRight          = false;
bool     juncHasStraight       = false;
bool     juncIsFinish          = false;
bool     juncCheckedAhead      = false;
char     juncChosenMove        = 'S'; // 'L', 'S', 'R', 'B', 'E'
uint32_t juncWaitStartMs       = 0;
bool     juncIgnoreActive      = false;
float    juncIgnoreStartMm     = 0.0f;

// Junction sweep, accurate turn & centering state
bool     juncSwept             = false;
bool     juncRawL              = false;
bool     juncRawR              = false;
float    juncHeadingYaw        = 0.0f;
uint32_t juncPosStartMs        = 0;
bool     juncPosMoving         = false;
uint8_t  juncSweepStep         = 0;
uint8_t  sweepHitsL            = 0;
uint8_t  sweepHitsR            = 0;
uint32_t lastSweepIrMs         = 0;
float    juncAdvOffsetMm       = 0.0f;
bool     juncTurnCenterPending = false;
bool     juncCenterRetried     = false;
float    juncTurnTargetYaw     = 0.0f;
int      juncTurnFirstDir      = 1;
float    centerSearchSpanDeg   = 360.0f;
int      centerFirstDir        = 1;

// Junction dashboard telemetry state
char     juncTypeStr[20]       = "--";
char     juncMoveStr[16]       = "--";
char     juncPhaseStr[28]      = "--";
uint8_t  juncRawMask           = 0;
uint8_t  juncConfMask          = 0;
float    juncAdvMm             = 0.0f;
uint16_t juncCount             = 0;
uint16_t juncFalseCount        = 0;

// Connectivity & confidence window state
int8_t   mainIdx               = 3;
int16_t  lastCleanErr          = 0;
bool     juncCandActive        = false;
bool     juncDecided           = false;
float    candStartMm           = 0.0f;
float    candLastOuterMm       = 0.0f;
int16_t  candFrozenErr         = 0;
uint16_t candFrames            = 0;
uint16_t candConnLFrames       = 0;
uint16_t candConnRFrames       = 0;
uint16_t candInvalidFrames     = 0;
uint16_t candAllOnFrames       = 0;
uint8_t  candEndCount          = 0;

// Confidence window dashboard telemetry state
char     juncVerdictStr[12]    = "--";
uint8_t  candFracLPct          = 0;
uint8_t  candFracRPct          = 0;
float    candWidthMm           = 0.0f;
uint16_t candLastInvalid       = 0;
bool     juncUsedSweep         = false;
uint16_t juncConfCount         = 0;
uint16_t juncUnsureCount       = 0;
uint16_t juncRejectCount       = 0;

// Fast IR burst, jitter gate & finish confirmation state
bool     hasPrevPidErr         = false;
int16_t  prevPidErr            = 0;
uint8_t  finishConfirmStreak   = 0;
bool     estopRequested        = false;

// Thread-safe sync between Core 0 & Core 1
portMUX_TYPE  syncMux    = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t cmdQueue   = nullptr;
TelemetryData sharedTel  = {};

// Push Button & Loop Timing
bool     lastBtnRaw    = false;
uint32_t btnPressStart = 0;
bool     btnWasDown    = false;
uint32_t lastLoopUs    = 0;
uint32_t loopCounter   = 0;
uint32_t lastHzMs      = 0;
uint16_t currentHz     = 0;
uint32_t lastTelMs     = 0;

// Forward declarations
void emergencyStop(const char *reason);
void resetJunctionState(bool clearDisplay);

// ==================== DASHBOARD CALLBACKS ====================
#if ENABLE_DASHBOARD
void dashboardPushCommand(const BotCommand &cmd) {
    if (cmd.type == CMD_ESTOP) {
        estopRequested = true;
    }
    if (cmdQueue) {
        if (xQueueSend(cmdQueue, &cmd, 0) != pdTRUE) {
            BotCommand drop;
            xQueueReceive(cmdQueue, &drop, 0);
            xQueueSend(cmdQueue, &cmd, 0);
        }
    }
}

void dashboardGetTelemetry(TelemetryData &out) {
    portENTER_CRITICAL(&syncMux);
    out = sharedTel;
    portEXIT_CRITICAL(&syncMux);
}

void dashboardBuildLogsJson(String &outJson) {
    outJson.reserve(2200);
    outJson = "{\"logs\":[";

    static char snapshot[LOG_LINES][LOG_LEN];
    uint16_t n, start;
    portENTER_CRITICAL(&syncMux);
    n     = logCount;
    start = (logCount < LOG_LINES) ? 0 : logHead;
    memcpy(snapshot, logBuf, sizeof(logBuf));
    portEXIT_CRITICAL(&syncMux);

    for (uint16_t i = 0; i < n; i++) {
        if (i > 0) outJson += ',';
        uint16_t idx = (start + i) % LOG_LINES;
        outJson += '"';
        for (const char *p = snapshot[idx]; *p; p++) {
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

void setJuncPhase(const char *phase) {
    strncpy(juncPhaseStr, phase, sizeof(juncPhaseStr) - 1);
    juncPhaseStr[sizeof(juncPhaseStr) - 1] = '\0';
}

void setJuncDisplay(const char *typeStr, const char *moveStr, const char *phase) {
    strncpy(juncTypeStr, typeStr, sizeof(juncTypeStr) - 1);
    juncTypeStr[sizeof(juncTypeStr) - 1] = '\0';
    strncpy(juncMoveStr, moveStr, sizeof(juncMoveStr) - 1);
    juncMoveStr[sizeof(juncMoveStr) - 1] = '\0';
    setJuncPhase(phase);
}

void setLedHardware(bool on) {
    flags.ledOn = on;
    digitalWrite(PIN_LED3, on ? HIGH : LOW);
}

void resetJunctionState(bool clearDisplay = true) {
    juncConfirmCount      = 0;
    juncCandL             = false;
    juncCandR             = false;
    juncHasLeft           = false;
    juncHasRight          = false;
    juncHasStraight       = false;
    juncIsFinish          = false;
    juncCheckedAhead      = false;
    juncChosenMove        = 'S';
    juncWaitStartMs       = 0;
    juncIgnoreActive      = false;
    juncIgnoreStartMm     = 0.0f;
    ignoreJuncAfterCenter = false;
    recoverTurnStarted    = false;
    recoverWaitStartMs    = 0;
    pidLineLostMs         = 0;
    juncSwept             = false;
    juncRawL              = false;
    juncRawR              = false;
    juncHeadingYaw        = 0.0f;
    juncPosStartMs        = 0;
    juncPosMoving         = false;
    juncSweepStep         = 0;
    lastSweepIrMs         = 0;
    juncAdvOffsetMm       = 0.0f;
    juncTurnCenterPending = false;
    juncCenterRetried     = false;
    juncTurnTargetYaw     = 0.0f;
    juncTurnFirstDir      = 1;
    centerSearchSpanDeg   = 360.0f;
    centerFirstDir        = 1;
    mainIdx               = 3;
    lastCleanErr          = 0;
    juncCandActive        = false;
    juncDecided           = false;
    candStartMm           = 0.0f;
    candLastOuterMm       = 0.0f;
    candFrozenErr         = 0;
    candFrames            = 0;
    candConnLFrames       = 0;
    candConnRFrames       = 0;
    candInvalidFrames     = 0;
    candAllOnFrames       = 0;
    candEndCount          = 0;
    hasPrevPidErr         = false;
    prevPidErr            = 0;
    finishConfirmStreak   = 0;
    if (clearDisplay) {
        sweepHitsL      = 0;
        sweepHitsR      = 0;
        juncRawMask     = 0;
        juncConfMask    = 0;
        juncAdvMm       = 0.0f;
        juncCount       = 0;
        juncFalseCount  = 0;
        strncpy(juncVerdictStr, "--", sizeof(juncVerdictStr) - 1);
        juncVerdictStr[sizeof(juncVerdictStr) - 1] = '\0';
        candFracLPct    = 0;
        candFracRPct    = 0;
        candWidthMm     = 0.0f;
        candLastInvalid = 0;
        juncUsedSweep   = false;
        juncConfCount   = 0;
        juncUnsureCount = 0;
        juncRejectCount = 0;
        setJuncDisplay("--", "--", "--");
    }
}

bool checkAbortRequested() {
    if (estopRequested) {
        estopRequested = false;
        emergencyStop("EMERGENCY STOP");
        return true;
    }
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == 'e' || c == 'E') {
            emergencyStop("EMERGENCY STOP (Key E)");
            return true;
        }
    }
    return false;
}

bool hasReadyCalibration() {
    if (!REQUIRE_CALIB_FOR_RUN) return true;
    if (!sensors.irCalibrated) {
        setStatus("Calibrate IR (360) first!");
        logMsg("RUN: Blocked - IR not calibrated.");
        return false;
    }
    if (flags.imuOn && sensors.imuFound && !sensors.imuCalibrated) {
        setStatus("Calibrate IMU first!");
        logMsg("RUN: Blocked - IMU not calibrated.");
        return false;
    }
    return true;
}

// ==================== CONNECTIVITY, BURST & CONFIDENCE HELPERS ====================
int frameRuns() {
    int runs = 0;
    bool inRun = false;
    for (int i = 0; i < IR_SENSOR_COUNT; i++) {
        bool on = sensors.isSensorOnLine(i, params.lineMode);
        if (on && !inRun) { runs++; inRun = true; }
        else if (!on)     { inRun = false; }
    }
    return runs;
}

void updateMainIdx() {
    if (!sensors.lineDetected) return;
    int onWidth = 0;
    for (int i = 0; i < IR_SENSOR_COUNT; i++) {
        if (sensors.isSensorOnLine(i, params.lineMode)) onWidth++;
    }
    if (frameRuns() == 1 && onWidth <= CONN_CLEAN_MAX_WIDTH &&
        __builtin_popcount((unsigned int)sensors.irInvalidMask) <= 1) {
        mainIdx      = (int8_t)constrain(((int)sensors.irPos + 500) / 1000, 0, 7);
        lastCleanErr = sensors.irErr;
    }
}

bool weakOn(int i) {
    if (i < 0 || i >= IR_SENSOR_COUNT) return false;
    if (sensors.irInvalidMask & (1u << i)) return false;
    if (params.lineMode == TRACK_LINE_WHITE) return sensors.irVal[i] < CONN_WEAK_THRESH;
    return sensors.irVal[i] > (1000 - CONN_WEAK_THRESH);
}

void connectedBranches(bool &L, bool &R) {
    L = false;
    R = false;
    auto isOnValid = [&](int idx) -> bool {
        if (idx < 0 || idx >= IR_SENSOR_COUNT) return false;
        if (sensors.irInvalidMask & (1u << idx)) return false;
        return sensors.isSensorOnLine(idx, params.lineMode);
    };
    if (!isOnValid(mainIdx)) return;

    int pos = mainIdx;
    bool bridged = false;
    while (pos > 0) {
        if (isOnValid(pos - 1)) {
            pos--;
        } else if (!bridged && pos >= 2 && weakOn(pos - 1) && isOnValid(pos - 2)) {
            bridged = true;
            pos -= 2;
        } else {
            break;
        }
    }
    L = (pos == 0);

    pos = mainIdx;
    bridged = false;
    while (pos < IR_SENSOR_COUNT - 1) {
        if (isOnValid(pos + 1)) {
            pos++;
        } else if (!bridged && pos <= IR_SENSOR_COUNT - 3 && weakOn(pos + 1) && isOnValid(pos + 2)) {
            bridged = true;
            pos += 2;
        } else {
            break;
        }
    }
    R = (pos == IR_SENSOR_COUNT - 1);
}

bool confirmFastWhiteJunctionBurst(bool wantL, bool wantR) {
    if (!JUNC_BURST_ENABLE || !flags.irOn || !sensors.irCalibrated) return true;
    uint16_t count = constrain((uint16_t)JUNC_BURST_SAMPLES, (uint16_t)50, (uint16_t)100);
    uint16_t hits = 0;

    for (uint16_t s = 0; s < count; s++) {
        if (checkAbortRequested()) return false;
        sensors.updateIR(params.lineMode);
        bool onL = sensors.isSensorOnLine(0, params.lineMode) && sensors.isSensorOnLine(1, params.lineMode);
        bool onR = sensors.isSensorOnLine(6, params.lineMode) && sensors.isSensorOnLine(7, params.lineMode);
        if (CONN_ENABLE) {
            bool cL = false, cR = false;
            connectedBranches(cL, cR);
            onL = onL || cL;
            onR = onR || cR;
        }
        bool matched = (wantL && onL) || (wantR && onR) || (!wantL && !wantR && (onL || onR));
        if (matched && __builtin_popcount((unsigned int)sensors.irInvalidMask) < 2) {
            hits++;
        }
        if ((s & 0x03) == 0x03) {
            sensors.updateIMU();
        }
    }
    sensors.updateIMU();
    bool ok = (hits >= JUNC_BURST_MIN_HITS);
    logMsg("BURST %u/%u hits -> %s", (unsigned)hits, (unsigned)count, ok ? "OK" : "NOISE");
    return ok;
}

void runGatedLinePID(int16_t rawErr, float dtSec) {
    int16_t startPwmL = motors.pwmL;
    int16_t startPwmR = motors.pwmR;

    int16_t err = rawErr;
    if (JITTER_GATE_ENABLE && hasPrevPidErr) {
        int32_t delta = (int32_t)err - (int32_t)prevPidErr;
        if (delta > JITTER_MAX_ERR_STEP)  err = (int16_t)((int32_t)prevPidErr + JITTER_MAX_ERR_STEP);
        if (delta < -JITTER_MAX_ERR_STEP) err = (int16_t)((int32_t)prevPidErr - JITTER_MAX_ERR_STEP);
    }
    prevPidErr = err;
    hasPrevPidErr = true;

    motors.stepLinePID(err, dtSec, params);

    if (JITTER_GATE_ENABLE) {
        if (motors.dTerm > JITTER_MAX_D_TERM || motors.dTerm < -JITTER_MAX_D_TERM) {
            float clampedD = constrain(motors.dTerm, -JITTER_MAX_D_TERM, JITTER_MAX_D_TERM);
            float corr = motors.pTerm + motors.iTerm + clampedD;
            int16_t adjL = (int16_t)constrain((int)roundf(params.basePwm + corr), -params.maxPwm, params.maxPwm);
            int16_t adjR = (int16_t)constrain((int)roundf(params.basePwm - corr), -params.maxPwm, params.maxPwm);
            motors.setMotors(adjL, adjR);
        }
        if (startPwmL != 0 || startPwmR != 0) {
            int16_t slewL = (int16_t)constrain((int)motors.pwmL, (int)startPwmL - JITTER_MAX_PWM_SLEW, (int)startPwmL + JITTER_MAX_PWM_SLEW);
            int16_t slewR = (int16_t)constrain((int)motors.pwmR, (int)startPwmR - JITTER_MAX_PWM_SLEW, (int)startPwmR + JITTER_MAX_PWM_SLEW);
            if (slewL != motors.pwmL || slewR != motors.pwmR) {
                motors.setMotors(slewL, slewR);
            }
        }
    }
}

void stepJuncCandidate(float dtSec) {
    float dL, dR, dAvg;
    sensors.getDistancesMM(dL, dR, dAvg);

    candFrames++;
    bool connL = false, connR = false;
    connectedBranches(connL, connR);
    if (connL) candConnLFrames++;
    if (connR) candConnRFrames++;

    if (__builtin_popcount((unsigned int)sensors.irInvalidMask) >= 2) candInvalidFrames++;

    int onCnt = 0;
    for (int i = 0; i < IR_SENSOR_COUNT; i++) {
        if (sensors.isSensorOnLine(i, params.lineMode)) onCnt++;
    }
    if (onCnt >= 7) candAllOnFrames++;

    bool cheapL = sensors.isSensorOnLine(0, params.lineMode) &&
                  sensors.isSensorOnLine(1, params.lineMode);
    bool cheapR = sensors.isSensorOnLine(6, params.lineMode) &&
                  sensors.isSensorOnLine(7, params.lineMode);
    if (cheapL || connL) juncRawL = true;
    if (cheapR || connR) juncRawR = true;
    juncRawMask = (juncRawL ? 1 : 0) | (juncRawR ? 2 : 0);

    if (cheapL || cheapR || connL || connR) {
        candLastOuterMm = dAvg;
        candEndCount = 0;
    } else {
        candEndCount++;
    }

    float traveled = dAvg - candStartMm;
    bool hitMax = (traveled >= JUNC_WINDOW_MAX_MM);
    if (candEndCount < JUNC_END_FRAMES && !hitMax) {
        runGatedLinePID(candFrozenErr, dtSec);
        return;
    }

    float width = candLastOuterMm - candStartMm;
    if (width < 0.0f) width = 0.0f;
    uint16_t activeFrames = (candFrames > candEndCount) ? (candFrames - candEndCount) : candFrames;
    float denom = (float)(activeFrames > 0 ? activeFrames : 1);
    float fracL = (float)candConnLFrames / denom;
    float fracR = (float)candConnRFrames / denom;
    bool claimL = (fracL >= JUNC_CONF_SIDE);
    bool claimR = (fracR >= JUNC_CONF_SIDE);
    bool longAllOn = hitMax && ((float)candAllOnFrames >= 0.6f * (float)(candFrames > 0 ? candFrames : 1));

    candFracLPct    = (uint8_t)constrain((int)roundf(fracL * 100.0f), 0, 100);
    candFracRPct    = (uint8_t)constrain((int)roundf(fracR * 100.0f), 0, 100);
    candWidthMm     = width;
    candLastInvalid = candInvalidFrames;

    enum CandVerdict : uint8_t { VERDICT_CONF, VERDICT_UNS, VERDICT_REJ };
    CandVerdict verdict;
    if (longAllOn) {
        verdict = VERDICT_CONF;
        claimL = true;
        claimR = true;
    } else if (max(fracL, fracR) < JUNC_REJECT_FRAC || width < JUNC_MIN_WIDTH_MM) {
        verdict = VERDICT_REJ;
    } else if ((claimL || claimR) &&
               (!claimL || fracL >= JUNC_CONF_HIGH) &&
               (!claimR || fracR >= JUNC_CONF_HIGH) &&
               (claimL  || fracL <= JUNC_CONF_OFF_MAX) &&
               (claimR  || fracR <= JUNC_CONF_OFF_MAX) &&
               width >= JUNC_MIN_WIDTH_MM && width <= JUNC_MAX_WIDTH_MM &&
               candInvalidFrames == 0) {
        verdict = VERDICT_CONF;
    } else {
        verdict = VERDICT_UNS;
    }

    const char *vShort = (verdict == VERDICT_CONF) ? "CONF"
                       : ((verdict == VERDICT_UNS) ? "UNS" : "REJ");
    logMsg("CAND W%.0f L%d%% R%d%% i%d %s",
           width, (int)candFracLPct, (int)candFracRPct, (int)candInvalidFrames, vShort);

    juncCandActive = false;

    if (verdict == VERDICT_REJ) {
        juncRejectCount++;
        juncUsedSweep = false;
        strncpy(juncVerdictStr, "REJECT", sizeof(juncVerdictStr) - 1);
        juncVerdictStr[sizeof(juncVerdictStr) - 1] = '\0';
        setJuncPhase("RESUMED");
        pidLineLostMs = 0;
        runGatedLinePID(sensors.irErr, dtSec);
        return;
    }

    motors.resetPID();
    motors.brake();

    if (verdict == VERDICT_CONF || !JUNC_VERIFY_UNSURE) {
        // The branch is already behind the bar here, so a stationary re-check cannot see it.
        bool unsure = (verdict == VERDICT_UNS);
        if (unsure) {
            claimL = (fracL >= JUNC_REJECT_FRAC);
            claimR = (fracR >= JUNC_REJECT_FRAC);
            juncUnsureCount++;
        } else {
            juncConfCount++;
        }
        juncUsedSweep = false;
        strncpy(juncVerdictStr, unsure ? "UNSURE" : "CONFIDENT", sizeof(juncVerdictStr) - 1);
        juncVerdictStr[sizeof(juncVerdictStr) - 1] = '\0';
        sensors.resetEncoders();
        juncSwept        = false;
        juncDecided      = true;
        juncHasLeft      = claimL;
        juncHasRight     = claimR;
        juncHasStraight  = false;
        juncIsFinish     = false;
        juncCheckedAhead = false;
        juncAdvOffsetMm  = traveled;
        juncAdvMm        = traveled;
        sweepHitsL       = 0;
        sweepHitsR       = 0;
        juncConfMask     = (juncHasLeft ? 1 : 0) | (juncHasRight ? 2 : 0);
        setJuncDisplay("--", "--", "ADVANCE");
        float remDist = SENSOR_TO_AXLE_MM - traveled;
        if (remDist < 0.0f) remDist = 0.0f;
        motors.startDist(remDist, juncHeadingYaw);
        botState = STATE_JUNC_ADVANCE;
        snprintf(statusMsg, sizeof(statusMsg), "JUNC: %s -> Adv %.0fmm", unsure ? "Unsure" : "Confident", remDist);
    } else {
        juncUnsureCount++;
        strncpy(juncVerdictStr, "UNSURE", sizeof(juncVerdictStr) - 1);
        juncVerdictStr[sizeof(juncVerdictStr) - 1] = '\0';
        bool burstPassed = confirmFastWhiteJunctionBurst(juncRawL, juncRawR);
        if (botState == STATE_ESTOP) return;

        if (JUNC_SWEEP_ENABLE && flags.imuOn && sensors.imuFound &&
            sensors.imuCalibrated && flags.encOn && burstPassed) {
            juncUsedSweep = true;
            sensors.resetEncoders();
            juncSwept        = true;
            juncDecided      = false;
            juncHasLeft      = false;
            juncHasRight     = false;
            juncHasStraight  = false;
            juncIsFinish     = false;
            juncCheckedAhead = false;
            juncPosStartMs   = millis();
            juncPosMoving    = false;
            juncSweepStep    = 0;
            sweepHitsL       = 0;
            sweepHitsR       = 0;
            juncAdvOffsetMm  = traveled;
            juncAdvMm        = traveled;
            juncConfMask     = 0;
            setJuncDisplay("--", "--", "DETECTED");
            botState = STATE_JUNC_POSITION;
            setStatus("JUNC: Unsure -> Verifying...");
        } else if (JUNC_BURST_ENABLE && flags.irOn && sensors.irCalibrated && !burstPassed) {
            juncFalseCount++;
            juncUsedSweep = false;
            setJuncDisplay("FALSE", "RESUME", "RESUMED");
            pidLineLostMs = 0;
            runGatedLinePID(sensors.irErr, dtSec);
        } else {
            juncUsedSweep = false;
            sensors.resetEncoders();
            juncSwept        = false;
            juncDecided      = false;
            juncHasLeft      = claimL || juncRawL;
            juncHasRight     = claimR || juncRawR;
            juncHasStraight  = false;
            juncIsFinish     = false;
            juncCheckedAhead = false;
            juncAdvOffsetMm  = traveled;
            juncAdvMm        = traveled;
            sweepHitsL       = 0;
            sweepHitsR       = 0;
            juncConfMask     = 0;
            setJuncDisplay("--", "--", "ADVANCE");
            float remDist = SENSOR_TO_AXLE_MM - traveled;
            if (remDist < 0.0f) remDist = 0.0f;
            motors.startDist(remDist, juncHeadingYaw);
            botState = STATE_JUNC_ADVANCE;
            snprintf(statusMsg, sizeof(statusMsg), "JUNC: Unsure -> Adv %.0fmm", remDist);
        }
    }
}

const char *juncTypeName(bool hasL, bool hasR, bool hasS, bool isFin) {
    if (isFin)                return "FINISH";
    if (hasL && hasR && hasS) return "CROSS";
    if (hasL && hasR)         return "T";
    if (hasL && hasS)         return "LEFT+STRAIGHT";
    if (hasL)                 return "LEFT";
    if (hasR && hasS)         return "RIGHT+STRAIGHT";
    if (hasR)                 return "RIGHT";
    return "STRAIGHT";
}

const char *juncMoveName(char m) {
    switch (m) {
        case 'L': return "LEFT (-90)";
        case 'S': return "STRAIGHT";
        case 'R': return "RIGHT (+90)";
        case 'B': return "BACK (180)";
        case 'E': return "STOP";
        default:  return "STOP";
    }
}

void sampleStraightAndFinish() {
    // Only judge straight/finish just past the junction, not 156 mm further on
    if (juncAdvMm > JUNCTION_CHECK_DIST_MM + 25.0f) return;

    int onCount = 0;
    for (int i = 0; i < IR_SENSOR_COUNT; i++) {
        if (sensors.isSensorOnLine(i, params.lineMode)) onCount++;
    }
    if (onCount == IR_SENSOR_COUNT) {
        if (FINISH_CONFIRM_ENABLE) {
            if (finishConfirmStreak < 255) finishConfirmStreak++;
            if (finishConfirmStreak >= FINISH_CONFIRM_FRAMES) {
                juncIsFinish = true;
            } else {
                juncHasStraight = true;
            }
        } else {
            juncIsFinish = true;
        }
    } else {
        finishConfirmStreak = 0;
        juncHasStraight =
            sensors.isSensorOnLine(2, params.lineMode) ||
            sensors.isSensorOnLine(3, params.lineMode) ||
            sensors.isSensorOnLine(4, params.lineMode) ||
            sensors.isSensorOnLine(5, params.lineMode);
    }
    if (juncIsFinish || !FINISH_CONFIRM_ENABLE || finishConfirmStreak >= FINISH_CONFIRM_FRAMES) {
        juncCheckedAhead = true;
    }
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
    maze.clear(true);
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
    estopRequested = false;
    motors.stop();
    motors.resetPID();
    chainIrAfterImu   = false;
    runPidAfterCenter = false;
    resetJunctionState(true);
    botState = STATE_ESTOP;
    setStatus(reason);
    logMsg("STOP: %s", reason);
}

// ==================== POLARITY & RETRY HELPERS ====================
uint8_t yawRetry = 0;
float   turnRequestDeg = 0.0f;

void loadPolarity() {
    prefs.begin("polar", true);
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

void fixEncoderSigns(int expL, int expR) {
    if (!ALLOW_AUTO_FLIP_POLARITY || !flags.encOn) return;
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

bool retryWithFlippedYaw(MoveResult r) {
    if (!ALLOW_AUTO_FLIP_POLARITY || r != MOVE_WRONG_DIR || yawRetry > 0) return false;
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
    runPidAfterCenter = false;
    resetJunctionState(true);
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
    runPidAfterCenter = false;
    resetJunctionState(true);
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

void startJuncSweep() {
    sweepHitsL    = 0;
    sweepHitsR    = 0;
    juncSweepStep = 0;
    lastSweepIrMs = 0;
    yawRetry      = 0;
    float target  = juncHeadingYaw - JUNC_SWEEP_DEG;
    turnRequestDeg = target - sensors.yawDeg;
    motors.startTurn(sensors.yawDeg, turnRequestDeg);
    setJuncPhase("SWEEP LEFT");
    setStatus("JUNC: Sweeping LEFT...");
    botState = STATE_JUNC_SWEEP;
}

void launchPidNow(bool ignoreNewJunctions = false) {
    if (!flags.irOn || !flags.motorOn) {
        setStatus("Enable IR & Motors first!");
        return;
    }
    motors.resetPID();
    pidLineLostMs       = 0;
    juncConfirmCount    = 0;
    juncCandL           = false;
    juncCandR           = false;
    juncCandActive      = false;
    juncDecided         = false;
    candEndCount        = 0;
    hasPrevPidErr       = false;
    prevPidErr          = 0;
    finishConfirmStreak = 0;

    if (ignoreNewJunctions && flags.encOn) {
        float dL, dR, dAvg;
        sensors.getDistancesMM(dL, dR, dAvg);
        juncIgnoreActive  = true;
        juncIgnoreStartMm = dAvg;
    } else {
        juncIgnoreActive  = false;
    }

    botState = STATE_PID_RUN;
    setStatus("PID Line Follow Running");
    logMsg("PID: Running (Base=%d Max=%d Kp=%.3f Ki=%.4f Kd=%.3f)",
           params.basePwm, params.maxPwm, params.kp, params.ki, params.kd);
}

void launchCenterLine(bool autoPidAfter, bool ignoreJuncOnResume = false,
                      float searchSpanDeg = 360.0f, int firstDir = 1) {
    if (!flags.irOn || !flags.motorOn) {
        setStatus("Enable IR & Motors first!");
        return;
    }
    if (autoPidAfter && !hasReadyCalibration()) {
        return;
    }
    sensors.updateIR(params.lineMode);
    sensors.updateIMU();

    yawRetry              = 0;
    runPidAfterCenter     = autoPidAfter;
    ignoreJuncAfterCenter = ignoreJuncOnResume;
    centerSearchSpanDeg   = searchSpanDeg;
    centerFirstDir        = firstDir;
    bool useImu           = (flags.imuOn && sensors.imuFound);

    motors.startCenterLine(sensors.yawDeg, sensors.lineDetected, useImu, searchSpanDeg, firstDir);
    botState = STATE_CENTER_LINE;
    setStatus(autoPidAfter ? "PID: Centering on line first..." : "Centering robot on line...");
    logMsg("CENTER: start (line=%d err=%+d span=%.0f)%s",
           sensors.lineDetected ? 1 : 0, sensors.irErr, searchSpanDeg,
           autoPidAfter ? " -> PID" : "");
}

void handleButtonShortPress() {
    if (botState == STATE_IDLE || botState == STATE_ESTOP) {
        resetJunctionState(true);
        if (maze.mode == MAZE_MODE_EXPLORE) {
            maze.clear(false);
        } else {
            maze.replayIdx = 0;
        }
        launchCenterLine(true, false);
    } else {
        emergencyStop("BTN STOP");
    }
}

void handleButtonClearAndCalib() {
    motors.stop();
    motors.resetPID();
    runPidAfterCenter = false;
    chainIrAfterImu   = false;
    resetJunctionState(true);
    botState          = STATE_IDLE;
    logMsg("BTN P5: Starting IMU + IR Calib");
    beginImuCalib(true);
}

// ==================== COMMAND HANDLER ====================
void processCommand(const BotCommand &cmd) {
    switch (cmd.type) {
        case CMD_ESTOP:
            emergencyStop("STOPPED");
            break;

        case CMD_RUN_PID:
            resetJunctionState(true);
            if (maze.mode == MAZE_MODE_EXPLORE) {
                maze.clear(false);
            } else {
                maze.replayIdx = 0;
            }
            launchCenterLine(true, false);
            break;

        case CMD_CENTER_LINE:
            resetJunctionState(true);
            launchCenterLine(false, false);
            break;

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
            juncIgnoreActive = false;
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
                runPidAfterCenter = false;
                resetJunctionState(true);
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
                runPidAfterCenter = false;
                resetJunctionState(true);
                sensors.resetEncoders();
                motors.startDist(cmd.value, sensors.yawDeg);
                botState = STATE_DIST_TEST;
                snprintf(statusMsg, sizeof(statusMsg), "Moving %.0f mm...", cmd.value);
                logMsg("TEST: Distance %.0f mm started", cmd.value);
            }
            break;

        case CMD_SET_PARAMS:
            if (!isfinite(cmd.params.kp) || !isfinite(cmd.params.ki) || !isfinite(cmd.params.kd)) {
                logMsg("PARAMS: rejected non-finite gains");
                break;
            }
            params = cmd.params;
            params.basePwm = constrain(params.basePwm, 30, 255);
            params.maxPwm  = constrain(params.maxPwm,  60, 255);
            if (params.kp < 0.0f) params.kp = 0.0f;
            if (params.ki < 0.0f) params.ki = 0.0f;
            if (params.kd < 0.0f) params.kd = 0.0f;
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

        case CMD_SET_MAZE_MODE:
            if ((uint8_t)roundf(cmd.value) == MAZE_MODE_REPLAY) {
                maze.loadSolvedFromNVS();
                maze.setMode(MAZE_MODE_REPLAY);
                setStatus(maze.solvedLen > 0 ? "Maze Mode: REPLAY" : "Replay empty; using LSRB");
                logMsg("MAZE: REPLAY mode (len=%u)", (unsigned)maze.solvedLen);
            } else {
                maze.setMode(MAZE_MODE_EXPLORE);
                setStatus("Maze Mode: EXPLORE");
                logMsg("MAZE: EXPLORE mode");
            }
            break;

        case CMD_CLEAR_PATH:
            maze.clear(true);
            setStatus("Maze path cleared");
            logMsg("MAZE: Path cleared");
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

    motors.stop();
    uint8_t bad = sensors.finishIrCalibration();
    digitalWrite(PIN_LED3, flags.ledOn ? HIGH : LOW);
    float turned = sensors.yawDeg - sweepBaseYaw;

    if (r == MOVE_OK) fixEncoderSigns(+1, -1);

    snprintf(lastTestMsg, sizeof(lastTestMsg), "IR Calib %s | Rot:%.0f BadMask:0x%02X",
             moveName(r), turned, bad);
    logMsg("CALIB: %s", lastTestMsg);

    botState = STATE_IDLE;
    if (r != MOVE_OK)               setStatus("IR Calib: spin failed, check motors/IMU");
    else if (!sensors.irCalibrated) setStatus("IR Calib: low contrast, put bar over line");
    else if (bad)                   setStatus("IR Calibrated (outer sensor backfilled)!");
    else                            setStatus("IR 360 Calibrated & Ready!");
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
    strncpy(sharedTel.statusMsg,   statusMsg,   sizeof(sharedTel.statusMsg)   - 1);
    sharedTel.statusMsg[sizeof(sharedTel.statusMsg) - 1] = '\0';
    strncpy(sharedTel.lastTestMsg, lastTestMsg, sizeof(sharedTel.lastTestMsg) - 1);
    sharedTel.lastTestMsg[sizeof(sharedTel.lastTestMsg) - 1] = '\0';
    strncpy(sharedTel.juncType,    juncTypeStr, sizeof(sharedTel.juncType)    - 1);
    sharedTel.juncType[sizeof(sharedTel.juncType) - 1] = '\0';
    strncpy(sharedTel.juncMove,    juncMoveStr, sizeof(sharedTel.juncMove)    - 1);
    sharedTel.juncMove[sizeof(sharedTel.juncMove) - 1] = '\0';
    strncpy(sharedTel.juncPhase,   juncPhaseStr,sizeof(sharedTel.juncPhase)   - 1);
    sharedTel.juncPhase[sizeof(sharedTel.juncPhase) - 1] = '\0';
    sharedTel.juncRaw           = juncRawMask;
    sharedTel.juncConf          = juncConfMask;
    sharedTel.sweepHitsL        = sweepHitsL;
    sharedTel.sweepHitsR        = sweepHitsR;
    sharedTel.juncAdvMm         = juncAdvMm;
    sharedTel.juncCount         = juncCount;
    sharedTel.juncFalseCount    = juncFalseCount;
    strncpy(sharedTel.juncVerdict, juncVerdictStr, sizeof(sharedTel.juncVerdict) - 1);
    sharedTel.juncVerdict[sizeof(sharedTel.juncVerdict) - 1] = '\0';
    sharedTel.candFracL         = candFracLPct;
    sharedTel.candFracR         = candFracRPct;
    sharedTel.candWidthMm       = candWidthMm;
    sharedTel.candInvalidFrames = candLastInvalid;
    sharedTel.juncUsedSweep     = juncUsedSweep;
    sharedTel.juncConfCount     = juncConfCount;
    sharedTel.juncUnsureCount   = juncUnsureCount;
    sharedTel.juncRejectCount   = juncRejectCount;
    sharedTel.mazeMode          = (uint8_t)maze.mode;
    sharedTel.pathLen           = maze.solvedLen;
    sharedTel.replayIdx         = maze.replayIdx;
    strncpy(sharedTel.pathRaw,    maze.rawPath,    sizeof(sharedTel.pathRaw)    - 1);
    sharedTel.pathRaw[sizeof(sharedTel.pathRaw) - 1] = '\0';
    strncpy(sharedTel.pathSolved, maze.solvedPath, sizeof(sharedTel.pathSolved) - 1);
    sharedTel.pathSolved[sizeof(sharedTel.pathSolved) - 1] = '\0';
    portEXIT_CRITICAL(&syncMux);
}

// ==================== SETUP & CORE 1 LOOP ====================
void setup() {
    Serial.begin(115200);
    pinMode(PIN_LED3, OUTPUT);
    pinMode(PIN_KEY3, INPUT_PULLUP);
    setLedHardware(false);

    cmdQueue = xQueueCreate(CMD_QUEUE_LEN, sizeof(BotCommand));

    logMsg("BOOT: ProjectX Bot Initializing...");
    loadParamsNVS();
    loadPolarity();
    maze.loadSolvedFromNVS();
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
    if (botState != STATE_CALIB_IMU) {
        sensors.updateIMU();
    }

    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == 'e' || c == 'E') {
            emergencyStop("EMERGENCY STOP (Key E)");
        }
    }

    bool nowBtn = (digitalRead(PIN_KEY3) == LOW);
    if (nowBtn && !lastBtnRaw) {
        btnPressStart = millis();
        btnWasDown    = true;
    }
    if (!nowBtn && lastBtnRaw && btnWasDown) {
        uint32_t held = millis() - btnPressStart;
        btnWasDown = false;
        if (held < 1000) {
            handleButtonShortPress();
        } else {
            handleButtonClearAndCalib();
        }
    }
    lastBtnRaw = nowBtn;

    BotCommand cmd = { CMD_NONE };
    if (cmdQueue && xQueueReceive(cmdQueue, &cmd, 0) == pdTRUE) {
        if (cmd.type != CMD_NONE) processCommand(cmd);
    }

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
        MoveResult r = motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, dtSec);
        if (retryWithFlippedYaw(r)) {
            float target = -motors.getStartYaw() + turnRequestDeg;
            motors.startTurn(sensors.yawDeg, target - sensors.yawDeg);
        } else if (r != MOVE_RUNNING) {
            motors.stop();
            snprintf(lastTestMsg, sizeof(lastTestMsg), "Turn %s | Tgt:%.1f Act:%.1f (%+.1f)",
                     moveName(r), motors.getTargetYaw(), sensors.yawDeg,
                     sensors.yawDeg - motors.getTargetYaw());
            logMsg("TEST: %s", lastTestMsg);
            botState = STATE_IDLE;
            setStatus(r == MOVE_OK ? "Turn test complete" : "Turn failed, see log");
        }
    } else if (botState == STATE_PID_RECOVER_TURN) {
        if (!recoverTurnStarted) {
            motors.brake();
            if (millis() - recoverWaitStartMs >= DEAD_END_WAIT_MS) {
                recoverTurnStarted = true;
                yawRetry = 0;
                turnRequestDeg = 180.0f;
                motors.startTurn(sensors.yawDeg, 180.0f);
                setStatus("DEAD END -> Turning 180 deg");
                logMsg("DEAD END: Starting 180 deg turn");
            }
        } else {
            MoveResult r = motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, dtSec);
            if (retryWithFlippedYaw(r)) {
                float target = -motors.getStartYaw() + turnRequestDeg;
                motors.startTurn(sensors.yawDeg, target - sensors.yawDeg);
            } else if (r == MOVE_OK) {
                motors.stop();
                recoverTurnStarted = false;
                recoverMoveStartMs = millis();
                recoverHoldYaw     = sensors.yawDeg;
                botState           = STATE_PID_RECOVER_MOVE;
                setStatus("DEAD END: 180 done -> Searching line");
                logMsg("DEAD END: 180 done -> Moving forward to find line");
            } else if (r != MOVE_RUNNING) {
                motors.stop();
                resetJunctionState(true);
                botState = STATE_IDLE;
                snprintf(lastTestMsg, sizeof(lastTestMsg), "DEAD END 180 %s", moveName(r));
                logMsg("DEAD END FAIL: 180 turn %s -> Stopped", moveName(r));
                setStatus("DEAD END STOP: 180 turn failed");
            }
        }
    } else if (botState == STATE_JUNC_POSITION) {
        float dL, dR, dAvg;
        sensors.getDistancesMM(dL, dR, dAvg);
        float totalFromTrig = dAvg + juncAdvOffsetMm;
        juncAdvMm = totalFromTrig;

        if (!juncPosMoving) {
            motors.brake();
            if (millis() - juncPosStartMs >= JUNC_STOP_MS) {
                float corr = JUNC_SWEEP_POS_MM - totalFromTrig;
                if (fabsf(corr) > 3.0f) {
                    juncPosMoving = true;
                    setJuncPhase("POSITIONING");
                    setStatus("JUNC: Positioning bar...");
                    if (juncAdvOffsetMm != 0.0f) {
                        juncAdvOffsetMm = totalFromTrig;
                        sensors.resetEncoders();
                        motors.startDist(corr, juncHeadingYaw);
                    } else {
                        motors.startDist(JUNC_SWEEP_POS_MM, juncHeadingYaw);
                    }
                } else {
                    startJuncSweep();
                }
            }
        } else {
            MoveResult r = motors.stepDist(dAvg, dL, dR, sensors.velAvg_mms, sensors.yawDeg, true, dtSec);
            if (r == MOVE_OK) {
                startJuncSweep();
            } else if (r != MOVE_RUNNING) {
                motors.stop();
                snprintf(lastTestMsg, sizeof(lastTestMsg), "JUNC FAIL: position (%s A:%.1f)", moveName(r), totalFromTrig);
                logMsg("JUNC FAIL: position (%s A:%.1f)", moveName(r), totalFromTrig);
                setStatus("JUNC FAIL: position");
                resetJunctionState(false);
                setJuncPhase("FAILED");
                botState = STATE_IDLE;
            }
        }
    } else if (botState == STATE_JUNC_SWEEP) {
        if (juncSweepStep < 2 && millis() - lastSweepIrMs >= JUNC_SWEEP_IR_PERIOD_MS) {
            lastSweepIrMs = millis();
            sensors.updateIR(params.lineMode);
            sensors.updateIMU();

            float off = sensors.yawDeg - juncHeadingYaw;
            if (off <= -JUNC_SWEEP_MIN_OFFSET) {
                bool adjL = false;
                for (int i = 0; i < 5; i++) {
                    if (sensors.isSensorOnLine(i, params.lineMode) &&
                        sensors.isSensorOnLine(i + 1, params.lineMode)) {
                        adjL = true;
                        break;
                    }
                }
                if (adjL && sweepHitsL < 255) sweepHitsL++;
            }
            if (off >= JUNC_SWEEP_MIN_OFFSET) {
                bool adjR = false;
                for (int i = 2; i < 7; i++) {
                    if (sensors.isSensorOnLine(i, params.lineMode) &&
                        sensors.isSensorOnLine(i + 1, params.lineMode)) {
                        adjR = true;
                        break;
                    }
                }
                if (adjR && sweepHitsR < 255) sweepHitsR++;
            }
        }

        MoveResult r = motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, dtSec);
        if (retryWithFlippedYaw(r)) {
            juncHeadingYaw = -juncHeadingYaw;
            float target = -motors.getStartYaw() + turnRequestDeg;
            motors.startTurn(sensors.yawDeg, target - sensors.yawDeg);
        } else if (r == MOVE_OK) {
            if (juncSweepStep == 0) {
                juncSweepStep  = 1;
                yawRetry       = 0;
                float target   = juncHeadingYaw + JUNC_SWEEP_DEG;
                turnRequestDeg = target - sensors.yawDeg;
                motors.startTurn(sensors.yawDeg, turnRequestDeg);
                setJuncPhase("SWEEP RIGHT");
                setStatus("JUNC: Sweeping RIGHT...");
            } else if (juncSweepStep == 1) {
                juncSweepStep  = 2;
                yawRetry       = 0;
                float target   = juncHeadingYaw;
                turnRequestDeg = target - sensors.yawDeg;
                motors.startTurn(sensors.yawDeg, turnRequestDeg);
                setJuncPhase("SWEEP RETURN");
                setStatus("JUNC: Returning to heading...");
            } else {
                motors.brake();
                juncHasLeft  = (sweepHitsL >= JUNC_SWEEP_MIN_HITS);
                juncHasRight = (sweepHitsR >= JUNC_SWEEP_MIN_HITS);

                if (!juncHasLeft && !juncHasRight) {
                    juncFalseCount++;
                    juncConfMask = 0;
                    setJuncDisplay("FALSE", "RESUME", "RESUMED");
                    snprintf(lastTestMsg, sizeof(lastTestMsg), "JUNC: FALSE (L:%u R:%u)", sweepHitsL, sweepHitsR);
                    logMsg("JUNC: false trigger (L hits %u, R hits %u) -> resume", sweepHitsL, sweepHitsR);
                    launchPidNow(true);
                } else {
                    float dL, dR, dAvg;
                    sensors.getDistancesMM(dL, dR, dAvg);
                    float advDone = dAvg + juncAdvOffsetMm;
                    sensors.resetEncoders();
                    juncAdvOffsetMm  = advDone;
                    juncAdvMm        = advDone;
                    juncHasStraight  = false;
                    juncIsFinish     = false;
                    juncCheckedAhead = false;
                    finishConfirmStreak = 0;
                    juncConfMask     = (juncHasLeft ? 1 : 0) | (juncHasRight ? 2 : 0);
                    setJuncPhase("ADVANCE");
                    float remDist = SENSOR_TO_AXLE_MM - advDone;
                    if (remDist < 0.0f) remDist = 0.0f;
                    motors.startDist(remDist, juncHeadingYaw);
                    botState = STATE_JUNC_ADVANCE;
                    snprintf(statusMsg, sizeof(statusMsg), "JUNC: Advancing %.0fmm to axle...", SENSOR_TO_AXLE_MM);
                    logMsg("JUNC: Sweep OK [L:%u R:%u] -> Adv %.0fmm (done %.1f)",
                           sweepHitsL, sweepHitsR, SENSOR_TO_AXLE_MM, advDone);
                }
            }
        } else if (r != MOVE_RUNNING) {
            motors.stop();
            snprintf(lastTestMsg, sizeof(lastTestMsg), "JUNC Sweep %s (step %u)", moveName(r), juncSweepStep);
            logMsg("JUNC FAIL: Sweep step %u %s", juncSweepStep, moveName(r));
            setStatus("JUNC FAIL: Sweep failed");
            resetJunctionState(false);
            setJuncPhase("FAILED");
            botState = STATE_IDLE;
        }
    } else if (botState == STATE_JUNC_ADVANCE) {
        fixEncoderSigns(1, 1);
        float dL, dR, dAvg;
        sensors.getDistancesMM(dL, dR, dAvg);
        float totalAdv = dAvg + juncAdvOffsetMm;
        juncAdvMm = totalAdv;

        if (!juncCheckedAhead) {
            sensors.updateIR(params.lineMode);
            sensors.updateIMU();

            if (totalAdv < JUNCTION_CHECK_DIST_MM) {
                if (!juncSwept && !juncDecided) {
                    if (CONN_ENABLE) {
                        bool cL = false, cR = false;
                        connectedBranches(cL, cR);
                        if (cL) juncHasLeft = true;
                        if (cR) juncHasRight = true;
                    } else {
                        if (sensors.isSensorOnLine(0, params.lineMode) &&
                            sensors.isSensorOnLine(1, params.lineMode)) juncHasLeft = true;
                        if (sensors.isSensorOnLine(6, params.lineMode) &&
                            sensors.isSensorOnLine(7, params.lineMode)) juncHasRight = true;
                    }
                }
            } else {
                sampleStraightAndFinish();
            }
        }

        bool yawHold = (flags.imuOn && sensors.imuCalibrated);
        MoveResult r = motors.stepDist(dAvg, dL, dR, sensors.velAvg_mms, sensors.yawDeg, yawHold, dtSec);
        if (r == MOVE_OK) {
            if (!juncCheckedAhead) {
                sensors.updateIR(params.lineMode);
                sampleStraightAndFinish();
            }

            motors.brake();
            const char *typeStr = juncTypeName(juncHasLeft, juncHasRight, juncHasStraight, juncIsFinish);

            juncChosenMove = maze.chooseNextMove(juncHasLeft, juncHasStraight, juncHasRight, juncIsFinish);
            if (juncChosenMove == 'E') {
                maze.saveSolvedToNVS();
            } else {
                int branchCount = (juncHasLeft ? 1 : 0) + (juncHasStraight ? 1 : 0) + (juncHasRight ? 1 : 0);
                if (maze.mode == MAZE_MODE_EXPLORE && (branchCount >= 2 || juncChosenMove == 'B')) {
                    maze.recordMove(juncChosenMove);
                }
            }

            const char *moveStr = juncMoveName(juncChosenMove);
            juncCount++;
            juncConfMask = (juncHasLeft ? 1 : 0) | (juncHasRight ? 2 : 0) |
                           (juncHasStraight ? 4 : 0) | (juncIsFinish ? 8 : 0);
            juncAdvMm = SENSOR_TO_AXLE_MM;
            setJuncDisplay(typeStr, moveStr, "WAIT 1s");

            snprintf(statusMsg,   sizeof(statusMsg),   "JUNC: %s -> %s", typeStr, moveStr);
            snprintf(lastTestMsg, sizeof(lastTestMsg), "JUNC: %s -> %s", typeStr, moveStr);
            logMsg("JUNC: %s -> %s (wait 1s)", typeStr, moveStr);

            juncWaitStartMs = millis();
            botState = STATE_JUNC_WAIT;
        } else if (r != MOVE_RUNNING) {
            motors.stop();
            snprintf(lastTestMsg, sizeof(lastTestMsg), "JUNC %.0fmm %s (A:%.1f L:%.0f R:%.0f)",
                     SENSOR_TO_AXLE_MM, moveName(r), totalAdv, dL, dR);
            logMsg("JUNC FAIL: %s", lastTestMsg);
            snprintf(statusMsg, sizeof(statusMsg), "JUNC FAIL: %.0fmm move failed", SENSOR_TO_AXLE_MM);
            resetJunctionState(false);
            setJuncPhase("FAILED");
            botState = STATE_IDLE;
        }
    } else if (botState == STATE_JUNC_WAIT) {
        motors.brake();
        if (millis() - juncWaitStartMs >= JUNCTION_WAIT_MS) {
            if (juncChosenMove == 'E') {
                motors.stop();
                setStatus("FINISH BOX reached - Stopped");
                logMsg("JUNC: FINISH -> Stopped (Path: %s)", maze.solvedPath);
                resetJunctionState(false);
                setJuncPhase("--");
                botState = STATE_IDLE;
            } else if (juncChosenMove == 'S') {
                logMsg("JUNC: Going STRAIGHT -> Resuming PID");
                setJuncPhase("RESUMED");
                launchPidNow(true);
            } else {
                if (!flags.imuOn || !sensors.imuFound || !sensors.imuCalibrated) {
                    motors.stop();
                    setStatus("JUNC FAIL: IMU not ready for turn");
                    logMsg("JUNC FAIL: IMU disabled or uncalibrated for turn");
                    resetJunctionState(false);
                    setJuncPhase("FAILED");
                    botState = STATE_IDLE;
                } else {
                    yawRetry = 0;
                    float turnAngle = (juncChosenMove == 'L') ? -90.0f
                                    : ((juncChosenMove == 'R') ? 90.0f : 180.0f);
                    if (juncSwept || juncDecided) {
                        float target = juncHeadingYaw + turnAngle;
                        turnRequestDeg = target - sensors.yawDeg;
                    } else {
                        turnRequestDeg = turnAngle;
                    }
                    juncTurnFirstDir  = (juncChosenMove == 'L') ? -1 : 1;
                    motors.startTurn(sensors.yawDeg, turnRequestDeg);
                    juncTurnTargetYaw = motors.getTargetYaw();
                    setJuncPhase("TURNING");
                    botState = STATE_JUNC_TURN;
                    snprintf(statusMsg, sizeof(statusMsg), "JUNC: Turning %+.0f deg...", turnAngle);
                    logMsg("JUNC: Starting %+.0f deg turn", turnAngle);
                }
            }
        }
    } else if (botState == STATE_JUNC_TURN) {
        MoveResult r = motors.stepTurn(sensors.yawDeg, sensors.gyroZ_dps, dtSec);
        if (retryWithFlippedYaw(r)) {
            if (juncSwept || juncDecided) juncHeadingYaw = -juncHeadingYaw;
            float target = -motors.getStartYaw() + turnRequestDeg;
            motors.startTurn(sensors.yawDeg, target - sensors.yawDeg);
            juncTurnTargetYaw = motors.getTargetYaw();
        } else if (r == MOVE_OK) {
            motors.stop();
            juncTurnTargetYaw = motors.getTargetYaw();
            logMsg("JUNC: Turn %+.0f OK (Err:%+.1f) -> Centering",
                   turnRequestDeg, sensors.yawDeg - juncTurnTargetYaw);
            juncTurnCenterPending = true;
            juncCenterRetried     = false;
            setJuncPhase("CENTERING");
            launchCenterLine(true, true, 35.0f, juncTurnFirstDir);
        } else if (r != MOVE_RUNNING) {
            motors.stop();
            snprintf(lastTestMsg, sizeof(lastTestMsg), "JUNC Turn %s (T:%.0f A:%.1f)",
                     moveName(r), motors.getTargetYaw(), sensors.yawDeg);
            logMsg("JUNC FAIL: %s", lastTestMsg);
            setStatus("JUNC FAIL: Turn failed (see log)");
            resetJunctionState(false);
            setJuncPhase("FAILED");
            botState = STATE_IDLE;
        }
    } else if (botState == STATE_DIST_TEST) {
        int dir = (motors.getTargetDist() >= 0.0f) ? 1 : -1;
        fixEncoderSigns(dir, dir);
        float dL, dR, dAvg;
        sensors.getDistancesMM(dL, dR, dAvg);
        bool yawHold = (flags.imuOn && sensors.imuCalibrated);
        MoveResult r = motors.stepDist(dAvg, dL, dR, sensors.velAvg_mms, sensors.yawDeg, yawHold, dtSec);
        if (r != MOVE_RUNNING) {
            motors.stop();
            snprintf(lastTestMsg, sizeof(lastTestMsg), "Dist %s | T:%.0f A:%.1f L:%.0f R:%.0f",
                     moveName(r), motors.getTargetDist(), dAvg, dL, dR);
            logMsg("TEST: %s", lastTestMsg);
            botState = STATE_IDLE;
            setStatus(r == MOVE_OK ? "Distance test complete" : "Dist failed, see log");
        }
    } else {
        sensors.updateIR(params.lineMode);

        if (botState == STATE_PID_RUN) {
            if (juncCandActive) {
                stepJuncCandidate(dtSec);
            } else {
                if (CONN_ENABLE) updateMainIdx();

                if (sensors.lineDetected) {
                    pidLineLostMs = 0;

                    if (juncIgnoreActive) {
                        if (!flags.encOn) {
                            juncIgnoreActive = false;
                        } else {
                            float dL, dR, dAvg;
                            sensors.getDistancesMM(dL, dR, dAvg);
                            if (fabsf(dAvg - juncIgnoreStartMm) >= JUNCTION_IGNORE_MM) {
                                juncIgnoreActive = false;
                            }
                        }
                    }

                    bool useConfWindow = (JUNC_CONF_ENABLE && CONN_ENABLE && flags.encOn && sensors.irCalibrated);
                    if (useConfWindow) {
                        if (!juncIgnoreActive) {
                            bool cheapL = sensors.isSensorOnLine(0, params.lineMode) &&
                                          sensors.isSensorOnLine(1, params.lineMode);
                            bool cheapR = sensors.isSensorOnLine(6, params.lineMode) &&
                                          sensors.isSensorOnLine(7, params.lineMode);
                            bool connL = false, connR = false;
                            connectedBranches(connL, connR);

                            if (cheapL || cheapR || connL || connR) {
                                float dL, dR, dAvg;
                                sensors.getDistancesMM(dL, dR, dAvg);
                                juncCandActive    = true;
                                candStartMm       = dAvg;
                                candLastOuterMm   = dAvg;
                                juncHeadingYaw    = sensors.yawDeg;
                                candFrozenErr     = lastCleanErr;
                                candFrames        = 0;
                                candConnLFrames   = 0;
                                candConnRFrames   = 0;
                                candInvalidFrames = 0;
                                candAllOnFrames   = 0;
                                candEndCount      = 0;
                                juncRawL          = (cheapL || connL);
                                juncRawR          = (cheapR || connR);
                                juncRawMask       = (juncRawL ? 1 : 0) | (juncRawR ? 2 : 0);
                                setJuncPhase("CANDIDATE");
                                stepJuncCandidate(dtSec);
                            } else {
                                runGatedLinePID(sensors.irErr, dtSec);
                            }
                        } else {
                            runGatedLinePID(sensors.irErr, dtSec);
                        }
                    } else {
                        bool triggered = false;
                        if (sensors.irCalibrated && !juncIgnoreActive) {
                            bool leftBranch = false, rightBranch = false;
                            if (CONN_ENABLE) {
                                connectedBranches(leftBranch, rightBranch);
                            } else {
                                leftBranch  = sensors.isSensorOnLine(0, params.lineMode) &&
                                              sensors.isSensorOnLine(1, params.lineMode);
                                rightBranch = sensors.isSensorOnLine(6, params.lineMode) &&
                                              sensors.isSensorOnLine(7, params.lineMode);
                            }

                            if (leftBranch || rightBranch) {
                                if (juncConfirmCount == 0) {
                                    juncCandL = false;
                                    juncCandR = false;
                                }
                                if (leftBranch)  juncCandL = true;
                                if (rightBranch) juncCandR = true;
                                juncConfirmCount++;

                                if (juncConfirmCount >= JUNCTION_DEBOUNCE_COUNT) {
                                    triggered = true;
                                    juncConfirmCount = 0;
                                }
                            } else {
                                juncConfirmCount = 0;
                                juncCandL = false;
                                juncCandR = false;
                            }
                        } else {
                            juncConfirmCount = 0;
                            juncCandL = false;
                            juncCandR = false;
                        }

                        if (triggered) {
                            bool burstPassed = confirmFastWhiteJunctionBurst(juncCandL, juncCandR);
                            if (botState == STATE_ESTOP) return;

                            if (JUNC_SWEEP_ENABLE && flags.imuOn && sensors.imuFound &&
                                sensors.imuCalibrated && flags.encOn && burstPassed) {
                                motors.resetPID();
                                motors.brake();
                                sensors.resetEncoders();
                                juncSwept        = true;
                                juncDecided      = false;
                                juncUsedSweep    = true;
                                juncRawL         = juncCandL;
                                juncRawR         = juncCandR;
                                juncHasLeft      = false;
                                juncHasRight     = false;
                                juncHasStraight  = false;
                                juncIsFinish     = false;
                                juncCheckedAhead = false;
                                finishConfirmStreak = 0;
                                juncHeadingYaw   = sensors.yawDeg;
                                juncPosStartMs   = millis();
                                juncPosMoving    = false;
                                juncSweepStep    = 0;
                                sweepHitsL       = 0;
                                sweepHitsR       = 0;
                                juncAdvOffsetMm  = 0.0f;
                                juncAdvMm        = 0.0f;
                                juncRawMask      = (juncRawL ? 1 : 0) | (juncRawR ? 2 : 0);
                                juncConfMask     = 0;
                                setJuncDisplay("--", "--", "DETECTED");
                                botState = STATE_JUNC_POSITION;
                                setStatus("JUNC: Stopping to verify...");
                                logMsg("JUNC: Trigger [L:%d R:%d] -> Positioning",
                                       juncRawL ? 1 : 0, juncRawR ? 1 : 0);
                            } else if (JUNC_BURST_ENABLE && flags.irOn && sensors.irCalibrated && !burstPassed) {
                                juncFalseCount++;
                                setJuncDisplay("FALSE", "RESUME", "RESUMED");
                                runGatedLinePID(sensors.irErr, dtSec);
                            } else {
                                motors.resetPID();
                                if (!flags.encOn) {
                                    motors.stop();
                                    resetJunctionState(false);
                                    setJuncPhase("FAILED");
                                    botState = STATE_IDLE;
                                    setStatus("JUNC FAIL: Encoders disabled");
                                    logMsg("JUNC FAIL: Encoders disabled for %.0fmm move", SENSOR_TO_AXLE_MM);
                                } else {
                                    juncSwept        = false;
                                    juncDecided      = false;
                                    juncUsedSweep    = false;
                                    juncRawL         = juncCandL;
                                    juncRawR         = juncCandR;
                                    juncHasLeft      = juncCandL;
                                    juncHasRight     = juncCandR;
                                    juncHasStraight  = false;
                                    juncIsFinish     = false;
                                    juncCheckedAhead = false;
                                    finishConfirmStreak = 0;
                                    juncAdvOffsetMm  = 0.0f;
                                    juncAdvMm        = 0.0f;
                                    sweepHitsL       = 0;
                                    sweepHitsR       = 0;
                                    juncRawMask      = (juncCandL ? 1 : 0) | (juncCandR ? 2 : 0);
                                    juncConfMask     = 0;
                                    setJuncDisplay("--", "--", "ADVANCE");
                                    sensors.resetEncoders();
                                    motors.startDist(SENSOR_TO_AXLE_MM, sensors.yawDeg);
                                    botState = STATE_JUNC_ADVANCE;
                                    snprintf(statusMsg, sizeof(statusMsg), "JUNC: Advancing %.0fmm to axle...", SENSOR_TO_AXLE_MM);
                                    logMsg("JUNC: Detected [L:%d R:%d] -> Advancing %.0fmm",
                                           juncHasLeft ? 1 : 0, juncHasRight ? 1 : 0, SENSOR_TO_AXLE_MM);
                                }
                            }
                        } else {
                            runGatedLinePID(sensors.irErr, dtSec);
                        }
                    }
                } else {
                    juncConfirmCount = 0;
                    juncCandL = false;
                    juncCandR = false;

                    if (pidLineLostMs == 0) pidLineLostMs = millis();
                    uint32_t lostLimit = LOST_LINE_RELOCK_ENABLE
                                             ? (uint32_t)(LINE_LOST_STOP_MS + LOST_LINE_RELOCK_MS)
                                             : (uint32_t)LINE_LOST_STOP_MS;
                    if (millis() - pidLineLostMs >= lostLimit) {
                        motors.brake();
                        pidLineLostMs = 0;
                        if (!flags.imuOn || !sensors.imuFound || !sensors.imuCalibrated) {
                            motors.stop();
                            resetJunctionState(true);
                            botState = STATE_IDLE;
                            setStatus("DEAD END: Stop (Calib IMU for 180!)");
                            logMsg("DEAD END: Line lost - IMU not calibrated, stopped.");
                        } else {
                            recoverWaitStartMs = millis();
                            recoverTurnStarted = false;
                            if (maze.mode == MAZE_MODE_EXPLORE) maze.recordMove('B');
                            botState = STATE_PID_RECOVER_TURN;
                            setStatus("DEAD END -> BACK (180)");
                            snprintf(lastTestMsg, sizeof(lastTestMsg), "JUNC: DEAD END -> BACK (180)");
                            logMsg("JUNC: DEAD END -> BACK (180) (brake 1s)");
                        }
                    } else if (LOST_LINE_RELOCK_ENABLE) {
                        int16_t relockErr = (lastCleanErr >= 0) ? 700 : -700;
                        runGatedLinePID(relockErr, dtSec);
                    } else {
                        runGatedLinePID(sensors.irErr, dtSec);
                    }
                }
            }
        } else if (botState == STATE_PID_RECOVER_MOVE) {
            if (sensors.lineDetected) {
                pidLineLostMs      = 0;
                recoverTurnStarted = false;
                launchPidNow(true);
            } else if (millis() - recoverMoveStartMs >= POST_TURN_SEARCH_MS) {
                motors.stop();
                resetJunctionState(true);
                botState = STATE_IDLE;
                snprintf(lastTestMsg, sizeof(lastTestMsg), "DEAD END: line not found");
                logMsg("DEAD END: line not found after 180 -> Stopped");
                setStatus("DEAD END STOP: line not found");
            } else {
                // Drive straight with yaw hold while searching for line after 180 turn
                int base = constrain((int)params.basePwm, 45, (int)params.maxPwm);
                float yawErr = (flags.imuOn && sensors.imuFound && sensors.imuCalibrated)
                                   ? (recoverHoldYaw - sensors.yawDeg)
                                   : 0.0f;
                int16_t corr = (int16_t)constrain(roundf(yawErr * 2.5f), -35.0f, 35.0f);
                motors.setMotors(base + corr, base - corr);
            }
        } else if (botState == STATE_CENTER_LINE) {
            sensors.updateIMU();
            const char *reason = nullptr;
            bool useImu = (flags.imuOn && sensors.imuFound);
            CenterResult cr = motors.stepCenterLine(
                sensors.lineDetected,
                sensors.irErr,
                sensors.yawDeg,
                sensors.gyroZ_dps,
                useImu,
                dtSec,
                reason);

            if (cr == CENTER_WRONG_DIR) {
                if (retryWithFlippedYaw(MOVE_WRONG_DIR)) {
                    if (juncTurnCenterPending) juncTurnTargetYaw = -juncTurnTargetYaw;
                    motors.startCenterLine(sensors.yawDeg, sensors.lineDetected, useImu,
                                           centerSearchSpanDeg, centerFirstDir);
                } else {
                    runPidAfterCenter = false;
                    motors.stop();
                    if (juncTurnCenterPending) {
                        resetJunctionState(false);
                        setJuncPhase("FAILED");
                    } else {
                        resetJunctionState(true);
                    }
                    setStatus("Center FAILED: Wrong gyro direction");
                    logMsg("CENTER: Wrong gyro direction");
                    botState = STATE_IDLE;
                }
            } else if (cr == CENTER_FAILED) {
                if (juncTurnCenterPending && !juncCenterRetried) {
                    juncCenterRetried = true;
                    yawRetry          = 0;
                    logMsg("JUNC: Center failed (%s) -> Retrying once", reason ? reason : "Error");
                    setStatus("JUNC: Retrying line search...");
                    motors.startCenterLine(sensors.yawDeg, sensors.lineDetected, useImu,
                                           centerSearchSpanDeg, centerFirstDir);
                } else {
                    runPidAfterCenter = false;
                    motors.stop();
                    if (juncTurnCenterPending) {
                        snprintf(lastTestMsg, sizeof(lastTestMsg), "JUNC: line not found after turn");
                        setStatus("JUNC: line not found after turn");
                        logMsg("JUNC FAIL: line not found after turn (%s)", reason ? reason : "Error");
                        resetJunctionState(false);
                        setJuncPhase("FAILED");
                    } else {
                        resetJunctionState(true);
                        snprintf(lastTestMsg, sizeof(lastTestMsg), "Center FAILED: %s", reason ? reason : "Error");
                        setStatus(reason ? reason : "Center failed");
                        logMsg("CENTER: %s", lastTestMsg);
                    }
                    botState = STATE_IDLE;
                }
            } else if (cr == CENTER_OK) {
                snprintf(lastTestMsg, sizeof(lastTestMsg), "Line Centered! Final Err: %+d", sensors.irErr);
                if (juncTurnCenterPending) {
                    logMsg("JUNC: Centered (Err:%+d, YawErr:%+.1f deg)",
                           sensors.irErr, sensors.yawDeg - juncTurnTargetYaw);
                    juncTurnCenterPending = false;
                    juncCenterRetried     = false;
                    setJuncPhase("RESUMED");
                } else {
                    logMsg("CENTER: %s", lastTestMsg);
                }
                if (runPidAfterCenter) {
                    bool ignoreAfter = ignoreJuncAfterCenter;
                    runPidAfterCenter     = false;
                    ignoreJuncAfterCenter = false;
                    launchPidNow(ignoreAfter);
                } else {
                    motors.stop();
                    setStatus("Line Centered!");
                    botState = STATE_IDLE;
                }
            }
        } else {
            motors.stop();
        }
    }

    if (millis() - lastTelMs >= 30) {
        lastTelMs = millis();
        publishTelemetry();
    }
}