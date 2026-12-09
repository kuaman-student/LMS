#pragma once
#include <Arduino.h>

// ==================== 0. COMPETITION SWITCH ====================
// 1 = Tuning / Practice (Wi-Fi Dashboard ON on Core 0)
// 0 = Competition Day  (Zero Wi-Fi/BT compiled - 100% Meshmerize legal)
#define ENABLE_DASHBOARD        1

// ==================== 1. HARDWARE PINOUT (ZERO COLLISION) ====================
// Pololu QTRX-8RC Reflectance Sensor Array (Digital RC - 100% Wi-Fi Safe)
// VCC -> 3.3V, GND -> GND | ODD & EVEN disconnected (floating = LEDs ON)
// Connect ONLY Pololu ODD pins: 15 (Leftmost) ---> 1 (Rightmost)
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
#define IMU_I2C_FREQ            400000  // Long jumper wires par dikkat aaye toh 100000 kar dena

// Status / Finish LED & Push Button
#define PIN_LED3                2       // GPIO 2 -> 220/330 Ohm -> RED LED+ -> GND
#define PIN_KEY3                5       // Push Button: GPIO 5 <-> GND (INPUT_PULLUP)

// ==================== 2. POLARITY FLAGS (Naya TB lagne par verify karna) ====================
#define LEFT_MOTOR_DIR          1       // Forward ulta ho toh -1 karo
#define RIGHT_MOTOR_DIR         1       // Forward ulta ho toh -1 karo
#define ENC_L_DIR               1       // Forward par negative ticks aayein toh -1 karo
#define ENC_R_DIR               1       // Forward par negative ticks aayein toh -1 karo
#define YAW_SIGN                1.0f    // Right turn par +90 chahiye; agar -90 aaye toh -1.0f karo

// ==================== 3. KINEMATICS & ARENA CONSTANTS ====================
#define WHEEL_DIAMETER_MM       30.0f
#define WHEEL_TRACK_MM          135.0f
#define GEAR_RATIO              30.0f
#define ENCODER_CPR             7.0f
#define TICKS_PER_MM            ((ENCODER_CPR * 4.0f * GEAR_RATIO) / (PI * WHEEL_DIAMETER_MM))

// Track Polarity: 0 = WHITE line on BLACK floor, 1 = BLACK line on WHITE floor
#define TRACK_LINE_WHITE        0
#define TRACK_LINE_BLACK        1
#define DEFAULT_LINE_MODE       TRACK_LINE_WHITE

#define INCH_FORWARD_MM         15.0f   // Branch continuity verification distance
#define END_ZONE_MM             50.0f   // Solid finish pad confirmation distance
#define DEAD_END_MM             10.0f   // Dead-end confirmation distance
#define WHEEL_CENTER_OFFSET_MM  35.0f   // Distance from QTRX bar to wheel axle

// Auto IR Calibration Sweep Constants
#define IR_CALIB_FWD_MM         15.0f   // Pehle 15mm aage jaakar +90 / -180 sweep karega
#define IR_CALIB_TURN_PWM       95      // Smooth sweep speed
#define DIST_TEST_PWM           115     // Encoder distance test max speed
#define TURN_TEST_MAX_PWM       135     // IMU turn test max speed

// ==================== 4. WIRELESS & PID PARAMETERS ====================
#define WIFI_AP_SSID            "LMS_PROJECTX_AP"
#define WIFI_AP_PASS            "projectx123"

#define CONTROL_LOOP_HZ         250     // Fixed 4ms control loop on Core 1
#define CONTROL_DT_US           (1000000UL / CONTROL_LOOP_HZ)

#define DEFAULT_KP              0.025f
#define DEFAULT_KI              0.000f
#define DEFAULT_KD              0.180f
#define DEFAULT_BASE_PWM        115
#define DEFAULT_MAX_PWM         190

// ==================== 5. SHARED STRUCTS & STATES ====================
enum BotState : uint8_t {
    STATE_IDLE = 0,
    STATE_CALIB_IMU,
    STATE_CALIB_IR,
    STATE_PID_RUN,
    STATE_TURN_TEST,
    STATE_DIST_TEST,
    STATE_ESTOP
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
    float          velL;      // mm/s
    float          velR;      // mm/s
    float          velAvg;    // mm/s
    int16_t        pwmL;
    int16_t        pwmR;
    float          pTerm;
    float          iTerm;
    float          dTerm;
    SubsystemFlags flags;
    BotParams      params;
    char           statusMsg[48];
    char           lastTestMsg[64];
};

enum CmdType : uint8_t {
    CMD_NONE = 0,
    CMD_START_AUTO,
    CMD_RUN_PID,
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
    CMD_RESET_NVS
};

struct BotCommand {
    CmdType        type;
    float          value;
    BotParams      params;
    SubsystemFlags flags;
};