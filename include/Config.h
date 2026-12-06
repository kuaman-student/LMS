#pragma once
#include <Arduino.h>

// Wi-Fi AP Credentials
#define WIFI_AP_SSID     "LMS_PROJECTX_AP"
#define WIFI_AP_PASS     "projectx123"

// ARC-16 Multiplexer Pins
#define PIN_MUX_S0       5
#define PIN_MUX_S1       18
#define PIN_MUX_S2       19
#define PIN_MUX_S3       23
#define PIN_ARC16_SIG    33   // ADC1_CH5 (Wi-Fi Safe)
// #define PIN_MUX_EN       13   // Active LOW enable

// GA12-N20 Encoders (Input-Only GPIOs)
#define PIN_ENC_L_A      39
#define PIN_ENC_L_B      36
#define PIN_ENC_R_A      34
#define PIN_ENC_R_B      35

// TB6612FNG Motor Driver
#define PIN_PWMA         14
#define PIN_AIN1         26
#define PIN_AIN2         27
#define PIN_PWMB         32
#define PIN_BIN1         25
#define PIN_BIN2         13 //

// LSM6DSO IMU (I2C @ 400kHz)
#define PIN_I2C_SDA      21
#define PIN_I2C_SCL      22
#define IMU_ADDR_PRIMARY 0x6B
#define IMU_ADDR_ALT     0x6A

// Status LED & Button
#define PIN_LED3         4
#define PIN_KEY3         16

// Kinematics & Default Tuning
#define WHEEL_DIAM_MM    30.0f
#define GEAR_RATIO       30.0f
#define ENCODER_CPR      7.0f
#define TICKS_PER_MM     ((ENCODER_CPR * 4.0f * GEAR_RATIO) / (PI * WHEEL_DIAM_MM))

#define DEFAULT_KP       0.025f
#define DEFAULT_KI       0.000f
#define DEFAULT_KD       0.180f
#define DEFAULT_BASE_PWM 115