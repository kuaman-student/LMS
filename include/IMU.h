#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "Config.h"

namespace IMU {
    uint8_t addr = IMU_ADDR_PRIMARY;
    bool ready = false;
    float gyroZBias = 0.0f;
    float rateZ = 0.0f;
    float yawDeg = 0.0f;
    unsigned long lastUs = 0;

    inline void writeReg(uint8_t reg, uint8_t val) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.write(val);
        Wire.endTransmission();
    }

    inline uint8_t readReg(uint8_t reg) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.endTransmission(false);
        Wire.requestFrom(addr, (uint8_t)1);
        return Wire.available() ? Wire.read() : 0;
    }

    inline int16_t readGyroZRaw() {
        Wire.beginTransmission(addr);
        Wire.write(0x26); // OUTZ_L_G
        Wire.endTransmission(false);
        Wire.requestFrom(addr, (uint8_t)2);
        if (Wire.available() < 2) return 0;
        uint8_t lo = Wire.read();
        uint8_t hi = Wire.read();
        return (int16_t)((hi << 8) | lo);
    }

    inline void calibrate(uint16_t samples = 300) {
        if (!ready) return;
        double sum = 0.0;
        digitalWrite(PIN_LED3, HIGH);
        for (uint16_t i = 0; i < samples; i++) {
            sum += (double)readGyroZRaw();
            delay(2);
        }
        digitalWrite(PIN_LED3, LOW);
        gyroZBias = (float)(sum / samples);
        yawDeg = 0.0f;
        lastUs = micros();
    }

    inline bool init() {
        Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
        addr = IMU_ADDR_PRIMARY;
        if (readReg(0x0F) != 0x6C) {
            addr = IMU_ADDR_ALT;
            if (readReg(0x0F) != 0x6C) {
                ready = false;
                return false;
            }
        }
        writeReg(0x12, 0x44); // CTRL3_C: BDU + IF_INC
        writeReg(0x11, 0x7C); // CTRL2_G: 833 Hz, ±2000 dps (70 mdps/LSB)
        writeReg(0x10, 0x00); // CTRL1_XL: Accel off
        ready = true;
        delay(30);
        calibrate(250);
        return true;
    }

    inline void update() {
        if (!ready) return;
        unsigned long nowUs = micros();
        float dt = (nowUs - lastUs) * 1e-6f;
        lastUs = nowUs;
        if (dt <= 0.0f || dt > 0.1f) return;

        float dps = ((float)readGyroZRaw() - gyroZBias) * 0.070f;
        if (fabs(dps) < 0.25f) dps = 0.0f;
        rateZ = dps;
        yawDeg += dps * dt;
    }
}