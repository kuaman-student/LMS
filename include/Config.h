#pragma once
#include <Arduino.h>

// ==================== 0. COMPETITION SWITCH ====================
// 1 = Practice / Testing (Wi-Fi Dashboard ON on Core 0)
// 0 = Competition Day   (Zero Wi-Fi/BT compiled - 100% Meshmerize legal)
#define ENABLE_DASHBOARD        1

// ==================== 1. HARDWARE PINOUT (ZERO COLLISION) ====================
#define IR_SENSOR_COUNT         8
#define QTRX_TIMEOUT_US         2500

static const uint8_t IR_PINS[IR_SENSOR_COUNT] = {
    23,  // Sensor 0 -> Pololu Pin 15 (Leftmost)
    19,  // Sensor 1 -> Pololu Pin 13
    18,  // Sensor 2 -> Pololu Pin 11
    17,  // Sensor 3 -> Pololu Pin 9
    16,  // Sensor 4 -> Pololu Pin 7
    13,  // Sensor 5 -> Pololu Pin 5
    4,   // Sensor 6 -> Pololu Pin 3
    15   // Sensor 7 -> Pololu Pin 1 (Rightmost)
};

// GA12-N20 Encoders (Input-Only GPIOs: 34-39)
#define PIN_ENC_L_A             39
#define PIN_ENC_L_B             36
#define PIN_ENC_R_A             34
#define PIN_ENC_R_B             35

// TB6612FNG Motor Driver (Tie STBY directly to 3.3V)
#define PIN_PWMA                14
#define PIN_AIN1                26
#define PIN_AIN2                27
#define PIN_PWMB                32
#define PIN_BIN1                25
#define PIN_BIN2                33

// LSM6DSO 6-DOF IMU (Hardware I2C)
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22
#define IMU_I2C_ADDR            0x6B
#define IMU_I2C_FREQ            400000

// Red Finish LED & Multi-Click Push Button
#define PIN_LED3                2       // Red LED (5 pts on Finish Box)
#define PIN_KEY3                5       // 1x=Calib, 2x=Dry, 3x=Actual (1x while running=E-Stop)

// ==================== 2. POLARITY & MECHANICAL TRIM ====================
#define LEFT_MOTOR_DIR          1       // Forward ulta ho toh -1 karo
#define RIGHT_MOTOR_DIR         1       // Forward ulta ho toh -1 karo
#define ENC_L_DIR               1       // Forward par negative ticks aayein toh -1 karo
#define ENC_R_DIR               1       // Forward par negative ticks aayein toh -1 karo
#define YAW_SIGN                1.0f    // Right turn = +90 deg (ulta ho toh -1.0f)
#define IR_CENTER_OFFSET        0       // Mechanical off-center trim (1000 units = ~10mm)

// ==================== 3. KINEMATICS & MESHMERIZE ARENA CONSTANTS ====================
#define WHEEL_DIAMETER_MM       30.0f
#define WHEEL_TRACK_MM          135.0f
#define GEAR_RATIO              30.0f
#define ENCODER_CPR             7.0f
#define TICKS_PER_MM            ((ENCODER_CPR * 4.0f * GEAR_RATIO) / (PI * WHEEL_DIAMETER_MM))

#define TRACK_LINE_WHITE        0       // Meshmerize: 30mm White vinyl on Black
#define TRACK_LINE_BLACK        1
#define DEFAULT_LINE_MODE       TRACK_LINE_WHITE

#define INCH_FORWARD_MM         15.0f   // Slant verification creep
#define END_ZONE_MM             52.0f   // 400x400mm White Finish Box confirm
#define DEAD_END_MM             12.0f   // All-black dead-end confirm
#define WHEEL_CENTER_OFFSET_MM  35.0f   // QTRX bar to wheel axle offset
#define MIN_JUNCTION_DIST_MM    45.0f   // Prevents double-counting same 30mm line
#define SPRINT_BRAKE_MM         140.0f  // Predictive deceleration buffer before junction

// Graph & Dijkstra Constants
#define MAX_PATH_STEPS          96
#define MAX_GRAPH_NODES         64
#define NODE_SNAP_MM            90.0f   // Absorbs 5%/20mm arena + encoder tolerance
#define DIJKSTRA_TURN_PENALTY   80.0f   // Equivalent mm penalty per 90-deg turn

// Calibration & Turn Speeds
#define IR_CALIB_TURN_DEG       360.0f
#define IR_CALIB_TURN_PWM       95
#define IR_CALIB_TIMEOUT_MS     9000
#define TURN_MAX_PWM            135
#define CREEP_PWM               88

// ==================== 4. CONTROL & WI-FI DEFAULTS ====================
#define WIFI_AP_SSID            "LMS_PROJECTX_AP"
#define WIFI_AP_PASS            "projectx123"

#define CONTROL_LOOP_HZ         250
#define CONTROL_DT_US           (1000000UL / CONTROL_LOOP_HZ)

#define DEFAULT_KP              0.025f
#define DEFAULT_KI              0.000f
#define DEFAULT_KD              0.180f
#define DEFAULT_EXPLORE_PWM     115
#define DEFAULT_SPRINT_PWM      195
#define DEFAULT_MAX_PWM         235

// Cascade PID Inner Loop Defaults (Gyro + Velocity)
#define CASCADE_OMEGA_SCALE     0.085f  // Maps IR outer output to deg/s target
#define CASCADE_GYRO_KP         0.38f
#define CASCADE_GYRO_KD         0.025f
#define CASCADE_VEL_KP          0.22f
#define CASCADE_VEL_KI          0.08f
#define PWM_TO_MMS_GAIN         4.5f    // Approx N20 30:1 speed scaling (mm/s per PWM)

// ==================== 5. ENUMS & SHARED STRUCTS ====================
enum BotState : uint8_t {
    STATE_IDLE = 0,
    STATE_CALIB_IMU,
    STATE_CALIB_IR,
    STATE_DRY_RUN,
    STATE_ACTUAL_RUN,
    STATE_FINISHED,
    STATE_ESTOP
};

enum RunMode : uint8_t  { MODE_DRY = 0, MODE_ACTUAL = 1 };
enum PidMode : uint8_t  { PID_NORMAL = 0, PID_CASCADE = 1 };
enum AlgoMode : uint8_t { ALGO_LSRB = 0, ALGO_DIJKSTRA = 1 };

struct PathStep {
    char    turn;       // 'L', 'R', 'S', 'B', 'E' (End)
    int8_t  heading;    // 0=N(0), 1=E(+90), 2=S(180), 3=W(-90) arriving at junction
    float   distMm;     // Corridor length leading INTO this junction
    int16_t x;          // Estimated grid X (mm)
    int16_t y;          // Estimated grid Y (mm)
};

struct BotParams {
    float   kp;
    float   ki;
    float   kd;
    int16_t explorePwm;
    int16_t sprintPwm;
    int16_t maxPwm;
    uint8_t lineMode;
    uint8_t runMode;    // 0=Dry, 1=Actual
    uint8_t pidMode;    // 0=Normal, 1=Cascade
    uint8_t algoMode;   // 0=LSRB, 1=Dijkstra
};

struct TelemetryData {
    uint8_t   state;
    uint16_t  loopHz;
    bool      irCalibrated;
    bool      imuCalibrated;
    bool      imuFound;
    bool      nvsSaved;
    bool      hasOptPath;
    bool      ledOn;
    bool      isError;
    uint16_t  paramRev;
    uint16_t  pathRev;
    uint32_t  timerMs;
    bool      timerRunning;
    uint16_t  rawCount;
    uint16_t  optCount;
    uint16_t  optIndex;
    float     rawTotalMm;
    float     optTotalMm;
    float     segDistMm;
    int8_t    heading;
    uint16_t  irVal[IR_SENSOR_COUNT];
    uint16_t  irPos;
    int16_t   irErr;
    float     yawDeg;
    float     gyroZ;
    int32_t   encL;
    int32_t   encR;
    float     distL;
    float     distR;
    float     velAvg;
    int16_t   pwmL;
    int16_t   pwmR;
    float     pTerm;
    float     iTerm;
    float     dTerm;
    BotParams params;
    char      statusMsg[64];
};

enum CmdType : uint8_t {
    CMD_NONE = 0,
    CMD_START,
    CMD_ESTOP,
    CMD_CALIB_BOTH,
    CMD_OPTIMIZE,
    CMD_RESET_PATH,
    CMD_RESET_TIMER,
    CMD_SET_MODE,
    CMD_SET_PID_MODE,
    CMD_SET_ALGO_MODE,
    CMD_SET_PARAMS,
    CMD_SAVE_NVS,
    CMD_CLEAR_NVS,
    CMD_TOGGLE_LED
};

struct BotCommand {
    CmdType   type;
    int32_t   iVal;
    BotParams params;
};