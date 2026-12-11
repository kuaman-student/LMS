#pragma once
#include <Arduino.h>

// ==================== 0. DASHBOARD SWITCH ====================
// 1 = Tuning / Practice (Wi-Fi Dashboard ON on Core 0)
// 0 = Wi-Fi/BT completely OFF (use Serial / button controls)
#define ENABLE_DASHBOARD        1

// ==================== 1. HARDWARE PINOUT ====================
#define IR_SENSOR_COUNT         8
#define QTRX_TIMEOUT_US         2500

static const uint8_t IR_PINS[IR_SENSOR_COUNT] = {
    23,  // Sensor 0 -> Leftmost
    13,  // Sensor 1
    19,  // Sensor 2
    18,  // Sensor 3
    17,  // Sensor 4
    16,  // Sensor 5
    4,   // Sensor 6
    15   // Sensor 7 -> Rightmost
};

// GA12-N20 Encoders (Input-Only GPIOs: 34-39)
#define PIN_ENC_L_A             39
#define PIN_ENC_L_B             36
#define PIN_ENC_R_A             34
#define PIN_ENC_R_B             35

// TB6612FNG Motor Driver (Tie STBY directly to 3.3V)
#define PIN_PWMB                14
#define PIN_BIN1                26
#define PIN_BIN2                27
#define PIN_PWMA                32
#define PIN_AIN2                25
#define PIN_AIN1                33

// LSM6DSO 6-DOF IMU (Hardware I2C)
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22
#define IMU_I2C_ADDR            0x6B
#define IMU_I2C_FREQ            400000

// Status LED & Push Button
#define PIN_LED3                2       // Red LED
#define PIN_KEY3                5       // Push Button: GPIO 5 <-> GND (INPUT_PULLUP)

// ==================== 2. POLARITY & SAFETY FLAGS ====================
#define LEFT_MOTOR_DIR          1       // Flip to -1 if left wheel runs backward
#define RIGHT_MOTOR_DIR         1       // Flip to -1 if right wheel runs backward
#define ENC_L_DIR               1       // Flip to -1 if pushing forward gives negative Left ticks
#define ENC_R_DIR               1       // Flip to -1 if pushing forward gives negative Right ticks
#define YAW_SIGN                -1.0f   // Default gyro Z sign; keep explicit (do not silently mask wiring faults)

// Set to 1 only if you intentionally want auto-flip on wrong direction
#define ALLOW_AUTO_FLIP_POLARITY 0
#define REQUIRE_CALIB_FOR_RUN    1

// ==================== 3. KINEMATICS & TEST CONSTANTS ====================
#define WHEEL_DIAMETER_MM       30.0f
#define WHEEL_TRACK_MM          135.0f
#define GEAR_RATIO              30.0f
#define ENCODER_CPR             7.0f
#define TICKS_PER_MM            ((ENCODER_CPR * 4.0f * GEAR_RATIO) / (PI * WHEEL_DIAMETER_MM))

// Track Polarity: 0 = WHITE line on BLACK floor, 1 = BLACK line on WHITE floor
#define TRACK_LINE_WHITE        0
#define TRACK_LINE_BLACK        1
#define DEFAULT_LINE_MODE       TRACK_LINE_WHITE

// Calibration, Turn, Distance & Center-on-Line Speeds
#define IR_CALIB_TURN_DEG       360.0f
#define IR_CALIB_RATE_DPS       110.0f  // spin speed during IR calibration
#define IR_CALIB_TIMEOUT_MS     12000
#define IR_MIN_CONTRAST_US      200     // each sensor needs (max - min) >= this

#define TURN_MAX_PWM            170     // ceiling only; speed is closed-loop on gyro
#define TURN_FF_PWM             45      // starting push, integrator adds the rest
#define TURN_MAX_RATE_DPS       220.0f
#define TURN_MIN_RATE_DPS       40.0f
#define TURN_TOL_DEG            2.0f

#define DIST_MAX_PWM            160
#define DIST_FF_PWM             40
#define DIST_MAX_VEL            200.0f  // mm/s
#define DIST_MIN_VEL            35.0f
#define DIST_TOL_MM             2.0f

#define CENTER_SEARCH_RATE_DPS  95.0f   // line search spin speed (closed-loop)
#define CENTER_SEARCH_PWM       110     // fallback spin PWM if IMU is off
#define CENTER_MAX_PWM          130     // fallback open-loop center ceiling
#define CENTER_MIN_PWM          80      // fallback open-loop center min PWM
#define CENTER_ERR_TOL          220     // balanced centering window on QTRX bar

// PID Line-Loss Safety Recovery (DEAD END)
#define LINE_LOST_STOP_MS       100     // ms with no line before recovery check
#define DEAD_END_WAIT_MS        1000    // pre-turn brake hold at dead end
#define POST_TURN_SEARCH_MS     1000    // ms to drive forward after 180 turn to reacquire line

// Junction Detection & LSRB Navigation
#define SENSOR_TO_AXLE_MM       156.0f  // QTRX bar distance ahead of wheel axle
#define JUNCTION_DEBOUNCE_COUNT 3       // consecutive IR readings to confirm branch (2-3)
#define JUNCTION_CHECK_DIST_MM  30.0f   // mm after detection to check straight / finish box
#define JUNCTION_WAIT_MS        1000    // non-blocking brake wait at junction before turn
#define JUNCTION_IGNORE_MM      40.0f   // ignore new junctions after leaving a junction
#define MAZE_MAX_PATH_LEN       128     // max recorded LSRB steps

// Junction Sweep Verification
#define JUNC_SWEEP_ENABLE        1
#define JUNC_SWEEP_DEG           20.0f   // swing each side
#define JUNC_SWEEP_POS_MM        12.0f   // bar position past trigger point before sweeping
#define JUNC_STOP_MS             150     // brake time after trigger before positioning
#define JUNC_SWEEP_MIN_OFFSET    14.0f   // only count evidence when |yaw - heading| >= this
#define JUNC_SWEEP_MIN_HITS      3       // IR samples needed to confirm a side
#define JUNC_SWEEP_IR_PERIOD_MS  10      // IR read period during sweep (protects 416 Hz gyro)

// Connectivity, Confidence Window & Glare Rejection
#define CONN_ENABLE              1
#define CONN_WEAK_THRESH         500     // calibrated units; "almost on" to bridge ONE dip (mode-aware)
#define CONN_CLEAN_MAX_WIDTH     3       // clean frame = exactly 1 run, <= this many sensors wide
#define JUNC_CONF_ENABLE         1
#define JUNC_WINDOW_MAX_MM       45.0f
#define JUNC_END_FRAMES          3
#define JUNC_MIN_WIDTH_MM        8.0f
#define JUNC_MAX_WIDTH_MM        35.0f
#define JUNC_CONF_HIGH           0.90f
#define JUNC_CONF_SIDE           0.60f
#define JUNC_CONF_OFF_MAX        0.10f
#define JUNC_REJECT_FRAC         0.40f
#define JUNC_VERIFY_UNSURE       0       // 0 = trust window evidence; 1 = old stop + burst + sweep
#define GLARE_REJECT_ENABLE      1
#define GLARE_MARGIN_US          150

// Fast IR Pre-Sweep Burst, Jitter/Slew/D Gate, Lost-Line & Finish Confirmation
#define JUNC_BURST_ENABLE        1
#define JUNC_BURST_SAMPLES       60      // fast IR reads (50-100) before sweeping; keep gyro fed
#define JUNC_BURST_MIN_HITS      20      // min line/branch hits in burst to confirm junction
#define JITTER_GATE_ENABLE       1
#define JITTER_MAX_ERR_STEP      900     // max |irErr - prevIrErr| per step before clamping
#define JITTER_MAX_D_TERM        65.0f   // clamp |dTerm| spike on poster wrinkles
#define JITTER_MAX_PWM_SLEW      36      // max PWM delta per tick relative to current motor PWM
#define LOST_LINE_RELOCK_ENABLE  1
#define LOST_LINE_RELOCK_MS      180     // short relock window before dead-end recovery
#define FINISH_CONFIRM_ENABLE    1
#define FINISH_CONFIRM_FRAMES    3       // repeated full-bar checks across advance to confirm finish

// ==================== 4. WI-FI, QUEUE & PID DEFAULTS ====================
#define WIFI_AP_SSID            "LMS_PROJECTX_AP"
#define WIFI_AP_PASS            "projectx123"
#define CMD_QUEUE_LEN           12

#define CONTROL_LOOP_HZ         250
#define CONTROL_DT_US           (1000000UL / CONTROL_LOOP_HZ)

#define DEFAULT_KP              0.025f
#define DEFAULT_KI              0.000f
#define DEFAULT_KD              0.180f
#define DEFAULT_BASE_PWM        110
#define DEFAULT_MAX_PWM         185

// ==================== 5. SHARED STRUCTS & STATES ====================
// Keep Dashboard.h STATES[] in the exact same order as this enum!
enum BotState : uint8_t {
    STATE_IDLE = 0,
    STATE_CALIB_IMU,
    STATE_CALIB_IR,
    STATE_PID_RUN,
    STATE_CENTER_LINE,
    STATE_PID_RECOVER_TURN,
    STATE_PID_RECOVER_MOVE,
    STATE_JUNC_ADVANCE,
    STATE_JUNC_WAIT,
    STATE_JUNC_TURN,
    STATE_TURN_TEST,
    STATE_DIST_TEST,
    STATE_ESTOP,
    STATE_JUNC_POSITION,
    STATE_JUNC_SWEEP
};

enum MazeRunMode : uint8_t {
    MAZE_MODE_EXPLORE = 0,
    MAZE_MODE_REPLAY  = 1
};

struct BotParams {
    float   kp;
    float   ki;
    float   kd;
    int16_t basePwm;
    int16_t maxPwm;
    uint8_t lineMode; // 0 = WHITE, 1 = BLACK
};

struct SubsystemFlags {
    bool irOn;
    bool imuOn;
    bool encOn;
    bool motorOn;
    bool ledOn;
};

struct TelemetryData {
    uint8_t        state;
    uint16_t       loopHz;
    bool           irCalibrated;
    bool           imuCalibrated;
    bool           imuFound;
    bool           nvsSaved;
    bool           lineDetected;
    uint16_t       paramRev;
    uint16_t       logRev;
    uint16_t       irVal[IR_SENSOR_COUNT];
    uint16_t       irMin[IR_SENSOR_COUNT];
    uint16_t       irMax[IR_SENSOR_COUNT];
    uint16_t       irPos;
    int16_t        irErr;
    float          yawDeg;
    float          gyroZ;
    int32_t        encL;
    int32_t        encR;
    float          distL;
    float          distR;
    float          distAvg;
    float          velL;
    float          velR;
    float          velAvg;
    int16_t        pwmL;
    int16_t        pwmR;
    float          pTerm;
    float          iTerm;
    float          dTerm;
    SubsystemFlags flags;
    BotParams      params;
    char           statusMsg[56];
    char           lastTestMsg[64];
    char           juncType[20];
    char           juncMove[16];
    char           juncPhase[28];
    uint8_t        juncRaw;
    uint8_t        juncConf;
    uint8_t        sweepHitsL;
    uint8_t        sweepHitsR;
    float          juncAdvMm;
    uint16_t       juncCount;
    uint16_t       juncFalseCount;
    char           juncVerdict[12];
    uint8_t        candFracL;
    uint8_t        candFracR;
    float          candWidthMm;
    uint16_t       candInvalidFrames;
    bool           juncUsedSweep;
    uint16_t       juncConfCount;
    uint16_t       juncUnsureCount;
    uint16_t       juncRejectCount;
    uint8_t        mazeMode;
    uint16_t       pathLen;
    uint16_t       replayIdx;
    char           pathRaw[48];
    char           pathSolved[48];
};

enum CmdType : uint8_t {
    CMD_NONE = 0,
    CMD_RUN_PID,
    CMD_CENTER_LINE,
    CMD_ESTOP,
    CMD_CALIB_IMU,
    CMD_CALIB_IR,
    CMD_CALIB_BOTH,
    CMD_ZERO_YAW,
    CMD_ZERO_ENC,
    CMD_TURN,
    CMD_DIST,
    CMD_SET_PARAMS,
    CMD_SET_FLAGS,
    CMD_SAVE_NVS,
    CMD_RESET_NVS,
    CMD_CLEAR_NVS,
    CMD_SET_MAZE_MODE,
    CMD_CLEAR_PATH
};

struct BotCommand {
    CmdType        type;
    float          value;
    BotParams      params;
    SubsystemFlags flags;
};