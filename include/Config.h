// Config.h
#pragma once
#include <Arduino.h>

// ==================== 0. DASHBOARD SWITCH ====================
// 1 = Tuning / Practice (Wi-Fi Dashboard ON on Core 0)
// 0 = Wi-Fi/BT completely OFF (use Serial / button controls)
#define ENABLE_DASHBOARD            1

// ==================== 1. HARDWARE PINOUT ====================
#define IR_SENSOR_COUNT             8
#define QTRX_TIMEOUT_US             2500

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
#define PIN_ENC_L_A                 39
#define PIN_ENC_L_B                 36
#define PIN_ENC_R_A                 34
#define PIN_ENC_R_B                 35

// TB6612FNG Motor Driver (Tie STBY directly to 3.3V)
#define PIN_PWMB                    14
#define PIN_BIN1                    26
#define PIN_BIN2                    27
#define PIN_PWMA                    32
#define PIN_AIN2                    25
#define PIN_AIN1                    33

// LSM6DSO 6-DOF IMU (Hardware I2C)
#define PIN_I2C_SDA                 21
#define PIN_I2C_SCL                 22
#define IMU_I2C_ADDR                0x6B
#define IMU_I2C_FREQ                400000

// Status LED & Push Button
#define PIN_LED3                    2       // Red LED
#define PIN_KEY3                    5       // Push Button: GPIO 5 <-> GND (INPUT_PULLUP)

// ==================== 2. POLARITY & SAFETY FLAGS ====================
#define LEFT_MOTOR_DIR              1       // Flip to -1 if left wheel runs backward
#define RIGHT_MOTOR_DIR             1       // Flip to -1 if right wheel runs backward
#define ENC_L_DIR                   1       // Flip to -1 if pushing forward gives negative Left ticks
#define ENC_R_DIR                   1       // Flip to -1 if pushing forward gives negative Right ticks
#define YAW_SIGN                    -1.0f   // Default gyro Z sign (CW = +yaw, CCW = -yaw)

#define ALLOW_AUTO_FLIP_POLARITY    0       // Keep 0 in competition so wiring bugs are never masked
#define REQUIRE_CALIB_FOR_RUN       1       // Require IR (+ IMU if enabled) calibration before PID run

// ==================== 3. KINEMATICS & MOTION CONSTANTS ====================
#define WHEEL_DIAMETER_MM           30.0f
#define WHEEL_TRACK_MM              135.0f
#define GEAR_RATIO                  30.0f
#define ENCODER_CPR                 7.0f
#define TICKS_PER_MM                ((ENCODER_CPR * 4.0f * GEAR_RATIO) / (PI * WHEEL_DIAMETER_MM))

// Track Polarity: 0 = WHITE line on BLACK floor, 1 = BLACK line on WHITE floor
#define TRACK_LINE_WHITE            0
#define TRACK_LINE_BLACK            1
#define DEFAULT_LINE_MODE           TRACK_LINE_WHITE

// IR & IMU Calibration
#define IR_CALIB_TURN_DEG           360.0f
#define IR_CALIB_RATE_DPS           110.0f
#define IR_CALIB_TIMEOUT_MS         12000
#define IR_MIN_CONTRAST_US          200     // Each sensor needs (max - min) >= this

// Closed-Loop Gyro Turn
#define TURN_MAX_PWM                170
#define TURN_FF_PWM                 45
#define TURN_MAX_RATE_DPS           220.0f
#define TURN_MIN_RATE_DPS           40.0f
#define TURN_TOL_DEG                2.0f

// Closed-Loop Encoder Distance
#define DIST_MAX_PWM                160
#define DIST_FF_PWM                 40
#define DIST_MAX_VEL                200.0f  // mm/s
#define DIST_MIN_VEL                35.0f
#define DIST_TOL_MM                 2.0f

// Line Search & Centering
#define CENTER_SEARCH_RATE_DPS      95.0f
#define CENTER_SEARCH_PWM           110
#define CENTER_MAX_PWM              130
#define CENTER_MIN_PWM              80
#define CENTER_ERR_TOL              220
#define POST_TURN_SEARCH_SPAN_DEG   45.0f   // Bounded +/- scan after 90/180 turn

// ==================== 4. CLEAN JUNCTION & LSRB PARAMETERS ====================
#define SENSOR_TO_AXLE_MM           156.0f  // Distance from QTRX bar to wheel axle
#define JUNCTION_DEBOUNCE_COUNT     3       // Consecutive ticks (12 ms @ 250 Hz) to confirm side branch
#define JUNCTION_SIDE_CAPTURE_MM    28.0f   // Window after trigger to capture both L & R branches (for T/Cross)
#define JUNCTION_STRAIGHT_MIN_MM    24.0f   // Start checking straight/finish once bar clears cross-line
#define JUNCTION_STRAIGHT_MAX_MM    65.0f   // Stop checking straight/finish before advancing full 156 mm
#define JUNCTION_WAIT_MS            250     // Short brake settle at axle before turning
#define JUNCTION_IGNORE_MM          55.0f   // Ignore re-triggers right after leaving a junction
#define FINISH_CONFIRM_FRAMES       4       // Consecutive all-8-sensor frames to confirm FINISH box
#define MAZE_MAX_PATH_LEN           128     // Max recorded LSRB decisions

// Glare & Signal Filtering
#define GLARE_REJECT_ENABLE         1
#define GLARE_MARGIN_US             150
#define JITTER_GATE_ENABLE          1
#define JITTER_MAX_ERR_STEP         900     // Max |irErr - prevIrErr| per 4 ms tick
#define JITTER_MAX_D_TERM           65.0f   // Clamp |dTerm| spike
#define JITTER_MAX_PWM_SLEW         40      // Max PWM step per tick from current motor output

// Dead-End Detection & Recovery
#define LINE_LOST_RELOCK_MS         180     // Short grace window on sharp curves before declaring dead-end
#define DEAD_END_WAIT_MS            250     // Brake hold before 180-deg dead-end turn
#define POST_TURN_SEARCH_MS         900     // Yaw-held straight advance after 180 turn to reacquire line

// ==================== 5. WI-FI, QUEUE & PID DEFAULTS ====================
#define WIFI_AP_SSID                "LMS_PROJECTX_AP"
#define WIFI_AP_PASS                "projectx123"
#define CMD_QUEUE_LEN               12

#define CONTROL_LOOP_HZ             250
#define CONTROL_DT_US               (1000000UL / CONTROL_LOOP_HZ)

#define DEFAULT_KP                  0.025f
#define DEFAULT_KI                  0.000f
#define DEFAULT_KD                  0.180f
#define DEFAULT_BASE_PWM            110
#define DEFAULT_MAX_PWM             185

// ==================== 6. SHARED STRUCTS & STATES ====================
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
    STATE_ESTOP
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
    float          juncAdvMm;
    uint16_t       juncCount;
    uint16_t       juncFalseCount;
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