// Sensors.h
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <QTRSensors.h>
#include <soc/gpio_reg.h>
#include "Config.h"

class Sensors {
public:
    QTRSensors qtr;
    uint16_t irVal[IR_SENSOR_COUNT] = {0};
    uint16_t irPos = 3500;
    int16_t  irErr = 0;
    uint8_t  irInvalidMask = 0;
    bool     irCalibrated = false;
    bool     lineDetected = false;

    bool     imuFound = false;
    bool     imuCalibrated = false;
    float    yawDeg = 0.0f;
    float    gyroZ_dps = 0.0f;

    float    velL_mms = 0.0f;
    float    velR_mms = 0.0f;
    float    velAvg_mms = 0.0f;

    // Runtime polarity (defaults from Config.h)
    float    yawSign = YAW_SIGN;
    int8_t   encLDir = ENC_L_DIR;
    int8_t   encRDir = ENC_R_DIR;

    void flipYawSign() {
        yawSign = -yawSign;
        yawDeg = -yawDeg;
        _prevGyroZ = -_prevGyroZ;
        gyroZ_dps = -gyroZ_dps;
    }
    void flipEncL() { encLDir = -encLDir; _lastVelEncL = -_lastVelEncL; }
    void flipEncR() { encRDir = -encRDir; _lastVelEncR = -_lastVelEncR; }

    void begin() {
        _instance = this;

        // 1. Pololu QTRX-8RC
        qtr.setTypeRC();
        qtr.setSensorPins(IR_PINS, IR_SENSOR_COUNT);
        qtr.setTimeout(QTRX_TIMEOUT_US);

        // 2. Quadrature Encoders (Input-only GPIOs 34-39)
        pinMode(PIN_ENC_L_A, INPUT);
        pinMode(PIN_ENC_L_B, INPUT);
        pinMode(PIN_ENC_R_A, INPUT);
        pinMode(PIN_ENC_R_B, INPUT);
        setEncEnabled(true);

        // 3. LSM6DSO 6-DOF IMU
        Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
        Wire.setClock(IMU_I2C_FREQ);
        initIMUHardware();
    }

    // ==================== POWER TOGGLES ====================
    void setIrEnabled(bool en) {
        _irOn = en;
        if (!en) {
            lineDetected = false;
            irInvalidMask = 0;
            for (int i = 0; i < IR_SENSOR_COUNT; i++) {
                _sensorOn[i] = false;
                pinMode(IR_PINS[i], INPUT);
            }
        }
    }

    void setImuEnabled(bool en) {
        if (_imuOn == en) return;
        _imuOn = en;
        if (!imuFound) return;
        if (en) {
            imuWriteReg(0x11, 0x68); // Gyro 416 Hz, +-1000 dps
            delay(20);
            _lastImuUs = micros();
            _prevGyroZ = 0.0f;
        } else {
            imuWriteReg(0x11, 0x00); // Gyro Power-Down
            gyroZ_dps = 0.0f;
        }
    }

    void setEncEnabled(bool en) {
        if (_encOn == en && _encAttached) return;
        _encOn = en;
        if (en) {
            uint32_t in1 = REG_READ(GPIO_IN1_REG);
            _prevStateL = (((in1 >> (PIN_ENC_L_A - 32)) & 1) << 1) | ((in1 >> (PIN_ENC_L_B - 32)) & 1);
            _prevStateR = (((in1 >> (PIN_ENC_R_A - 32)) & 1) << 1) | ((in1 >> (PIN_ENC_R_B - 32)) & 1);
            attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeftTrampoline, CHANGE);
            attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeftTrampoline, CHANGE);
            attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRightTrampoline, CHANGE);
            attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRightTrampoline, CHANGE);
            _encAttached = true;
            _lastVelMs = millis();
            getEncoders(_lastVelEncL, _lastVelEncR);
        } else if (_encAttached) {
            detachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A));
            detachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B));
            detachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A));
            detachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B));
            _encAttached = false;
            velL_mms = velR_mms = velAvg_mms = 0.0f;
        }
    }

    // ==================== IR ARRAY FUNCTIONS ====================
    void resetIrCalibration() {
        for (int i = 0; i < IR_SENSOR_COUNT; i++) {
            _calLo[i] = QTRX_TIMEOUT_US;
            _calHi[i] = 0;
        }
        _calBadMask = 0;
        irInvalidMask = 0;
        irCalibrated = false;
    }

    // Single non-blocking-style QTR read (<= 2.5 ms) so 416 Hz gyro stays responsive
    void calibrateIrOnce() {
        if (!_irOn) return;
        uint16_t raw[IR_SENSOR_COUNT];
        qtr.read(raw);
        for (int i = 0; i < IR_SENSOR_COUNT; i++) {
            if (raw[i] < _calLo[i]) _calLo[i] = raw[i];
            if (raw[i] > _calHi[i]) _calHi[i] = raw[i];
        }
    }

    // Backfills weak/glare-affected sensors if at least 4 sensors have valid contrast
    uint8_t finishIrCalibration() {
        uint8_t bad = 0;
        int goodCnt = 0;
        uint32_t sumLo = 0, sumHi = 0;

        for (int i = 0; i < IR_SENSOR_COUNT; i++) {
            if (_calHi[i] < _calLo[i] + IR_MIN_CONTRAST_US) {
                bad |= (uint8_t)(1u << i);
            } else {
                goodCnt++;
                sumLo += _calLo[i];
                sumHi += _calHi[i];
            }
        }

        if (goodCnt >= 4) {
            uint16_t avgLo = (uint16_t)(sumLo / goodCnt);
            uint16_t avgHi = (uint16_t)(sumHi / goodCnt);
            for (int i = 0; i < IR_SENSOR_COUNT; i++) {
                if (bad & (1u << i)) {
                    _calLo[i] = avgLo;
                    _calHi[i] = avgHi;
                }
            }
            irCalibrated = true;
        } else {
            irCalibrated = false;
        }
        _calBadMask = bad;
        return bad;
    }

    bool isSensorOnLine(int idx, uint8_t lineMode) const {
        if (idx < 0 || idx >= IR_SENSOR_COUNT) return false;
        if (irCalibrated) {
            if (lineMode == TRACK_LINE_BLACK && _allTimeout) return false;
            return (lineMode == TRACK_LINE_WHITE) ? (irVal[idx] < 350) : (irVal[idx] > 650);
        }
        return _sensorOn[idx];
    }

    int countSensorsOnLine(uint8_t lineMode) const {
        int cnt = 0;
        for (int i = 0; i < IR_SENSOR_COUNT; i++) {
            if (isSensorOnLine(i, lineMode)) cnt++;
        }
        return cnt;
    }

    void updateIR(uint8_t lineMode) {
        if (!_irOn) {
            lineDetected = false;
            irInvalidMask = 0;
            for (int i = 0; i < IR_SENSOR_COUNT; i++) _sensorOn[i] = false;
            return;
        }

        uint16_t raw[IR_SENSOR_COUNT];
        qtr.read(raw);

        bool allTimeout = true;
        for (int i = 0; i < IR_SENSOR_COUNT; i++) {
            if (raw[i] < QTRX_TIMEOUT_US - 25) allTimeout = false;
        }
        _allTimeout = allTimeout;

        if (irCalibrated) {
            uint32_t wSum = 0, wTotal = 0;
            int onCnt = 0;
            uint8_t invMask = 0;

            for (int i = 0; i < IR_SENSOR_COUNT; i++) {
                long span = max(1L, (long)_calHi[i] - (long)_calLo[i]);
                long n = ((long)raw[i] - (long)_calLo[i]) * 1000L / span;
                irVal[i] = (uint16_t)constrain(n, 0L, 1000L);

                if (GLARE_REJECT_ENABLE && ((_calBadMask & (1u << i)) == 0)) {
                    int32_t rSigned = (int32_t)raw[i];
                    int32_t loBound = (int32_t)_calLo[i] - (int32_t)GLARE_MARGIN_US;
                    int32_t hiBound = (int32_t)_calHi[i] + (int32_t)GLARE_MARGIN_US;
                    if (rSigned < loBound || rSigned > hiBound) {
                        invMask |= (uint8_t)(1u << i);
                    }
                }

                bool on = (lineMode == TRACK_LINE_WHITE) ? (irVal[i] < 350) : (irVal[i] > 650);
                if (lineMode == TRACK_LINE_BLACK && allTimeout) on = false;
                _sensorOn[i] = on;
                if (on) onCnt++;

                uint32_t w = (lineMode == TRACK_LINE_WHITE) ? (1000 - irVal[i]) : irVal[i];
                if (w < 250) w = 0;
                wSum += w * (i * 1000UL);
                wTotal += w;
            }

            irInvalidMask = invMask;
            lineDetected = (onCnt > 0);
            if (lineDetected && wTotal > 0) irPos = (uint16_t)(wSum / wTotal);
            else irPos = (irPos < 3500) ? 0 : 7000;
            irErr = (int16_t)irPos - 3500;
        } else {
            irInvalidMask = 0;
            uint16_t minR = QTRX_TIMEOUT_US, maxR = 0;
            for (int i = 0; i < IR_SENSOR_COUNT; i++) {
                irVal[i] = raw[i];
                _sensorOn[i] = false;
                if (raw[i] < minR) minR = raw[i];
                if (raw[i] > maxR) maxR = raw[i];
            }

            if ((maxR - minR) < 250 || allTimeout) {
                lineDetected = false;
                irPos = (irPos < 3500) ? 0 : 7000;
                irErr = (int16_t)irPos - 3500;
            } else {
                uint16_t mid = (minR + maxR) / 2;
                uint32_t wSum = 0, wTotal = 0;
                int onCnt = 0;
                for (int i = 0; i < IR_SENSOR_COUNT; i++) {
                    bool on = (lineMode == TRACK_LINE_WHITE) ? (raw[i] + 60 < mid) : (raw[i] > mid + 60);
                    _sensorOn[i] = on;
                    if (on) {
                        onCnt++;
                        uint32_t w = (lineMode == TRACK_LINE_WHITE) ? (maxR - raw[i]) : (raw[i] - minR);
                        wSum += w * (i * 1000UL);
                        wTotal += w;
                    }
                }
                lineDetected = (onCnt > 0 && onCnt < IR_SENSOR_COUNT);
                if (lineDetected && wTotal > 0) irPos = (uint16_t)(wSum / wTotal);
                else irPos = (irPos < 3500) ? 0 : 7000;
                irErr = (int16_t)irPos - 3500;
            }
        }
    }

    void copyIrMinMax(uint16_t outMin[IR_SENSOR_COUNT], uint16_t outMax[IR_SENSOR_COUNT]) const {
        for (int i = 0; i < IR_SENSOR_COUNT; i++) {
            outMin[i] = irCalibrated ? _calLo[i] : 0;
            outMax[i] = irCalibrated ? _calHi[i] : QTRX_TIMEOUT_US;
        }
    }

    // ==================== IMU FUNCTIONS ====================
    void startImuCalibration() {
        if (!imuFound || !_imuOn) return;
        _calibSum = 0;
        _calibCount = 0;
        _calibDiscard = 35;
        _calibMin = 32767;
        _calibMax = -32768;
        _calibWaitUntil = millis() + 350;
        imuCalibrated = false;
    }

    bool stepImuCalibration(int &outSpread) {
        if (!imuFound || !_imuOn) { outSpread = 0; return true; }
        if (millis() < _calibWaitUntil) return false;
        if ((imuReadReg(0x1E) & 0x02) == 0) return false;

        int16_t raw = 0;
        if (!readGyroZRaw(raw)) return false;

        if (_calibDiscard > 0) {
            _calibDiscard--;
            return false;
        }

        _calibSum += raw;
        if (raw < _calibMin) _calibMin = raw;
        if (raw > _calibMax) _calibMax = raw;
        _calibCount++;

        if (_calibCount >= 300) {
            _gyroZBias = (float)_calibSum / (float)_calibCount;
            yawDeg = 0.0f;
            _prevGyroZ = 0.0f;
            gyroZ_dps = 0.0f;
            _lastImuUs = micros();
            imuCalibrated = true;
            outSpread = (int)(_calibMax - _calibMin);
            return true;
        }
        return false;
    }

    void zeroYaw() {
        yawDeg = 0.0f;
        _prevGyroZ = 0.0f;
        _lastImuUs = micros();
    }

    void updateIMU() {
        if (!imuFound || !_imuOn) return;
        if ((imuReadReg(0x1E) & 0x02) == 0) return;

        int16_t raw = 0;
        if (!readGyroZRaw(raw)) return;

        uint32_t now = micros();
        float dt = (now - _lastImuUs) * 1e-6f;
        _lastImuUs = now;
        if (dt <= 0.0f || dt > 0.15f) return;

        float bias = imuCalibrated ? _gyroZBias : 0.0f;
        float gz = (raw - bias) * 0.035f * yawSign; // +-1000 dps -> 35 mdps/LSB
        if (imuCalibrated && fabsf(gz) < 0.35f) gz = 0.0f;

        yawDeg += 0.5f * (_prevGyroZ + gz) * dt;
        _prevGyroZ = gz;
        gyroZ_dps = gz;
    }

    // ==================== ENCODER & VELOCITY FUNCTIONS ====================
    void getEncoders(int32_t &L, int32_t &R) {
        portENTER_CRITICAL(&_encMux);
        L = _encLeftRaw  * encLDir;
        R = _encRightRaw * encRDir;
        portEXIT_CRITICAL(&_encMux);
    }

    void resetEncoders() {
        portENTER_CRITICAL(&_encMux);
        _encLeftRaw  = 0;
        _encRightRaw = 0;
        portEXIT_CRITICAL(&_encMux);
        _lastVelEncL = 0;
        _lastVelEncR = 0;
        _lastVelMs = millis();
        velL_mms = velR_mms = velAvg_mms = 0.0f;
    }

    void getDistancesMM(float &dL, float &dR, float &dAvg) {
        int32_t L, R;
        getEncoders(L, R);
        dL = L / TICKS_PER_MM;
        dR = R / TICKS_PER_MM;
        dAvg = 0.5f * (dL + dR);
    }

    void updateVelocity() {
        if (!_encOn) { velL_mms = velR_mms = velAvg_mms = 0.0f; return; }
        uint32_t now = millis();
        uint32_t dtMs = now - _lastVelMs;
        if (dtMs < 20) return;

        int32_t curL, curR;
        getEncoders(curL, curR);
        float dtSec = dtMs * 0.001f;

        float rawVelL = ((curL - _lastVelEncL) / TICKS_PER_MM) / dtSec;
        float rawVelR = ((curR - _lastVelEncR) / TICKS_PER_MM) / dtSec;

        velL_mms   = 0.5f * velL_mms + 0.5f * rawVelL;
        velR_mms   = 0.5f * velR_mms + 0.5f * rawVelR;
        velAvg_mms = 0.5f * (velL_mms + velR_mms);

        _lastVelEncL = curL;
        _lastVelEncR = curR;
        _lastVelMs = now;
    }

private:
    uint16_t _calLo[IR_SENSOR_COUNT] = {0};
    uint16_t _calHi[IR_SENSOR_COUNT] = {0};
    uint8_t  _calBadMask = 0;
    bool     _sensorOn[IR_SENSOR_COUNT] = {false};
    bool     _allTimeout = false;

    bool _irOn = true;
    bool _imuOn = true;
    bool _encOn = true;
    bool _encAttached = false;

    uint8_t  _imuAddr = IMU_I2C_ADDR;
    float    _gyroZBias = 0.0f;
    float    _prevGyroZ = 0.0f;
    uint32_t _lastImuUs = 0;

    int64_t  _calibSum = 0;
    int      _calibCount = 0;
    int      _calibDiscard = 0;
    int16_t  _calibMin = 0, _calibMax = 0;
    uint32_t _calibWaitUntil = 0;

    volatile int32_t _encLeftRaw = 0;
    volatile int32_t _encRightRaw = 0;
    volatile uint8_t _prevStateL = 0;
    volatile uint8_t _prevStateR = 0;
    portMUX_TYPE     _encMux = portMUX_INITIALIZER_UNLOCKED;

    int32_t  _lastVelEncL = 0;
    int32_t  _lastVelEncR = 0;
    uint32_t _lastVelMs = 0;

    static Sensors* _instance;
    static const int8_t QEM[16];
    static void isrLeftTrampoline();
    static void isrRightTrampoline();

    void imuWriteReg(uint8_t reg, uint8_t val) {
        Wire.beginTransmission(_imuAddr);
        Wire.write(reg);
        Wire.write(val);
        Wire.endTransmission();
    }

    uint8_t imuReadReg(uint8_t reg) {
        Wire.beginTransmission(_imuAddr);
        Wire.write(reg);
        Wire.endTransmission(false);
        if (Wire.requestFrom(_imuAddr, (uint8_t)1) != 1) return 0;
        return Wire.read();
    }

    bool readGyroZRaw(int16_t &rawOut) {
        Wire.beginTransmission(_imuAddr);
        Wire.write(0x26);
        if (Wire.endTransmission(false) != 0) return false;
        if (Wire.requestFrom(_imuAddr, (uint8_t)2) != 2) return false;
        uint8_t lo = Wire.read();
        uint8_t hi = Wire.read();
        rawOut = (int16_t)((hi << 8) | lo);
        return true;
    }

    void initIMUHardware() {
        _imuAddr = 0x6B;
        if (imuReadReg(0x0F) != 0x6C) {
            _imuAddr = 0x6A;
            if (imuReadReg(0x0F) != 0x6C) {
                imuFound = false;
                return;
            }
        }
        imuWriteReg(0x12, 0x01); // SW_RESET
        delay(50);
        imuWriteReg(0x12, 0x44); // BDU=1, IF_INC=1
        imuWriteReg(0x10, 0x00); // Accel Power-Down
        imuWriteReg(0x11, 0x68); // Gyro 416 Hz, +-1000 dps
        delay(100);
        imuFound = true;
        _lastImuUs = micros();
    }
};

// ==================== OUT-OF-LINE STATIC & IRAM DEFINITIONS ====================
Sensors* Sensors::_instance = nullptr;

DRAM_ATTR const int8_t Sensors::QEM[16] = {
    0,  1, -1,  0,
   -1,  0,  0,  1,
    1,  0,  0, -1,
    0, -1,  1,  0
};

void IRAM_ATTR Sensors::isrLeftTrampoline() {
    if (!_instance) return;
    uint32_t in1 = REG_READ(GPIO_IN1_REG);
    uint8_t a = (in1 >> (PIN_ENC_L_A - 32)) & 1;
    uint8_t b = (in1 >> (PIN_ENC_L_B - 32)) & 1;
    uint8_t curr = (a << 1) | b;
    _instance->_encLeftRaw += QEM[(_instance->_prevStateL << 2) | curr];
    _instance->_prevStateL = curr;
}

void IRAM_ATTR Sensors::isrRightTrampoline() {
    if (!_instance) return;
    uint32_t in1 = REG_READ(GPIO_IN1_REG);
    uint8_t a = (in1 >> (PIN_ENC_R_A - 32)) & 1;
    uint8_t b = (in1 >> (PIN_ENC_R_B - 32)) & 1;
    uint8_t curr = (a << 1) | b;
    _instance->_encRightRaw += QEM[(_instance->_prevStateR << 2) | curr];
    _instance->_prevStateR = curr;
}