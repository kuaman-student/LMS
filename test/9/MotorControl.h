// MotorControl.h
#pragma once
#include <Arduino.h>
#include <math.h>
#include "Config.h"
#include "Sensors.h"

class MotorControl {
public:
    int16_t lastPwmL = 0;
    int16_t lastPwmR = 0;
    float   lastP    = 0.0f;
    float   lastI    = 0.0f;
    float   lastD    = 0.0f;

    int8_t leftDir  = LEFT_MOTOR_DIR;
    int8_t rightDir = RIGHT_MOTOR_DIR;

    void flipLeftDir()  { leftDir  = -leftDir;  stop(); }
    void flipRightDir() { rightDir = -rightDir; stop(); }

    void begin() {
        pinMode(PIN_PWMA, OUTPUT);
        pinMode(PIN_AIN1, OUTPUT);
        pinMode(PIN_AIN2, OUTPUT);
        pinMode(PIN_PWMB, OUTPUT);
        pinMode(PIN_BIN1, OUTPUT);
        pinMode(PIN_BIN2, OUTPUT);

        // ESP32 Arduino Core 3.x LEDC API
        ledcAttach(PIN_PWMA, 20000, 8);
        ledcAttach(PIN_PWMB, 20000, 8);

        stop();
    }

    void stop() {
        setRawMotors(0, 0, false);
    }

    void brake() {
        setRawMotors(0, 0, true);
    }

    void resetPid() {
        _integral   = 0.0f;
        _prevErr    = 0.0f;
        _hasPrevErr = false;
        _dFilt      = 0.0f;
        lastP = lastI = lastD = 0.0f;
    }

    // Raw motor output with polarity, slew-rate limit, and power enable
    void setRawMotors(int16_t pwmL, int16_t pwmR, bool activeBrake = false) {
        if (!_motorOn) {
            pwmL = 0;
            pwmR = 0;
        }

        if (JITTER_GATE_ENABLE && (pwmL != 0 || pwmR != 0)) {
            int16_t maxStep = JITTER_MAX_PWM_SLEW;
            pwmL = (int16_t)constrain((int)pwmL, (int)lastPwmL - maxStep, (int)lastPwmL + maxStep);
            pwmR = (int16_t)constrain((int)pwmR, (int)lastPwmR - maxStep, (int)lastPwmR + maxStep);
        }

        pwmL = (int16_t)constrain((int)pwmL, -255, 255);
        pwmR = (int16_t)constrain((int)pwmR, -255, 255);

        int16_t outL = (int16_t)(pwmL * leftDir);
        int16_t outR = (int16_t)(pwmR * rightDir);

        driveChannelA(outL, activeBrake);
        driveChannelB(outR, activeBrake);

        lastPwmL = pwmL;
        lastPwmR = pwmR;
    }

    // Line-following PID with jitter gating & anti-windup
    void stepLinePID(int16_t err, bool lineDetected, uint8_t irInvalidMask,
                     const BotParams &params, float dtSec) {
        if (dtSec <= 0.0f || dtSec > 0.1f) dtSec = 0.004f;

        if (!_motorOn) {
            setRawMotors(0, 0, false);
            return;
        }

        if (!lineDetected) {
            // Hold last steering bias gently while searching/re-acquiring
            int16_t base = (int16_t)min<int16_t>(params.basePwm, 95);
            int16_t turnBias = (int16_t)constrain((int)(lastP * 0.6f), -65, 65);
            setRawMotors((int16_t)(base + turnBias), (int16_t)(base - turnBias), false);
            return;
        }

        int16_t gatedErr = err;
        if (JITTER_GATE_ENABLE && _hasPrevErr) {
            int16_t step = (int16_t)(err - _prevErr);
            if (irInvalidMask != 0 && abs(step) > JITTER_MAX_ERR_STEP) {
                gatedErr = (int16_t)(_prevErr + constrain((int)step, -JITTER_MAX_ERR_STEP, JITTER_MAX_ERR_STEP));
            }
        }
        _prevErr    = (float)gatedErr;
        _hasPrevErr = true;

        float pTerm = params.kp * (float)gatedErr;

        // Derivative on gated error with low-pass filter & spike clamp
        float rawDeriv = ((float)gatedErr - _dPrevErr) / dtSec;
        _dPrevErr = (float)gatedErr;
        float dRaw = params.kd * rawDeriv;
        if (JITTER_GATE_ENABLE) {
            dRaw = constrain(dRaw, -JITTER_MAX_D_TERM, JITTER_MAX_D_TERM);
        }
        _dFilt = 0.5f * _dFilt + 0.5f * dRaw;

        // Integral only when error is moderate (anti-windup)
        if (abs(gatedErr) < 1200) {
            _integral += (float)gatedErr * dtSec;
            _integral = constrain(_integral, -4000.0f, 4000.0f);
        } else {
            _integral *= 0.85f;
        }
        float iTerm = params.ki * _integral;

        lastP = pTerm;
        lastI = iTerm;
        lastD = _dFilt;

        float corr = pTerm + iTerm + _dFilt;
        int16_t capPwm = (int16_t)constrain((int)params.maxPwm, 60, 255);
        int16_t base   = (int16_t)constrain((int)params.basePwm, 0, (int)capPwm);

        int16_t pwmL = (int16_t)constrain((int)lroundf(base + corr), -capPwm, capPwm);
        int16_t pwmR = (int16_t)constrain((int)lroundf(base - corr), -capPwm, capPwm);

        setRawMotors(pwmL, pwmR, false);
    }

    // Closed-loop gyro turn (deg < 0 -> CCW / Left, deg > 0 -> CW / Right)
    void startTurn(float targetDeg, float currentYawDeg) {
        _turnTargetYaw = currentYawDeg + targetDeg;
        _turnOnTargetSinceMs = 0;
        _turnActive = true;
        _turnStartMs = millis();
    }

    bool stepTurn(const Sensors &sensors, bool &done) {
        done = false;
        if (!_turnActive) { done = true; return true; }

        if (!sensors.imuFound || !sensors.imuCalibrated) {
            stop();
            _turnActive = false;
            return false;
        }

        float errDeg = _turnTargetYaw - sensors.yawDeg;
        float absErr = fabsf(errDeg);

        if (absErr <= TURN_TOL_DEG) {
            brake();
            if (_turnOnTargetSinceMs == 0) _turnOnTargetSinceMs = millis();
            if (millis() - _turnOnTargetSinceMs >= 60) {
                _turnActive = false;
                done = true;
                return true;
            }
            return true;
        } else {
            _turnOnTargetSinceMs = 0;
        }

        if (millis() - _turnStartMs > 3000) {
            stop();
            _turnActive = false;
            return false;
        }

        float dir = (errDeg > 0.0f) ? 1.0f : -1.0f;
        float kpRate = 2.6f;
        float desiredRate = constrain(absErr * kpRate, (float)TURN_MIN_RATE_DPS, (float)TURN_MAX_RATE_DPS);
        float rateErr = desiredRate - fabsf(sensors.gyroZ_dps);

        float pwmMag = TURN_FF_PWM + rateErr * 0.45f + absErr * 0.55f;
        int16_t pwm = (int16_t)constrain((int)lroundf(pwmMag), TURN_FF_PWM, TURN_MAX_PWM);

        // Positive errDeg -> CW (+yaw) -> Left wheel forward, Right wheel backward
        int16_t pwmL = (int16_t)(dir * pwm);
        int16_t pwmR = (int16_t)(-dir * pwm);
        setRawMotors(pwmL, pwmR, false);
        return true;
    }

    bool isTurning() const { return _turnActive; }
    void cancelTurn() { _turnActive = false; }

    // Closed-loop encoder straight distance move (with optional yaw hold)
    void startDistanceMove(float targetDistMm, float currentDistAvg, bool holdYaw, float targetYawDeg) {
        _distTargetMm = currentDistAvg + targetDistMm;
        _distHoldYaw  = holdYaw;
        _distTargetYaw = targetYawDeg;
        _distOnTargetSinceMs = 0;
        _distActive = true;
        _distStartMs = millis();
    }

    bool stepDistanceMove(const Sensors &sensors, bool &done) {
        done = false;
        if (!_distActive) { done = true; return true; }

        float dL, dR, dAvg;
        const_cast<Sensors&>(sensors).getDistancesMM(dL, dR, dAvg);
        float remMm = _distTargetMm - dAvg;
        float absRem = fabsf(remMm);

        if (absRem <= DIST_TOL_MM) {
            brake();
            if (_distOnTargetSinceMs == 0) _distOnTargetSinceMs = millis();
            if (millis() - _distOnTargetSinceMs >= 50) {
                _distActive = false;
                done = true;
                return true;
            }
            return true;
        } else {
            _distOnTargetSinceMs = 0;
        }

        if (millis() - _distStartMs > 3000) {
            stop();
            _distActive = false;
            return false;
        }

        float dir = (remMm > 0.0f) ? 1.0f : -1.0f;
        float targetVel = constrain(absRem * 2.2f, (float)DIST_MIN_VEL, (float)DIST_MAX_VEL);
        float velErr = targetVel - fabsf(sensors.velAvg_mms);

        float baseMag = DIST_FF_PWM + velErr * 0.35f + absRem * 0.25f;
        int16_t basePwm = (int16_t)constrain((int)lroundf(baseMag), DIST_FF_PWM, DIST_MAX_PWM);

        int16_t yawCorr = 0;
        if (_distHoldYaw && sensors.imuFound && sensors.imuCalibrated) {
            float yawErr = _distTargetYaw - sensors.yawDeg;
            yawCorr = (int16_t)constrain((int)lroundf(yawErr * 2.2f), -30, 30);
        }

        int16_t pwmL = (int16_t)(dir * basePwm + yawCorr);
        int16_t pwmR = (int16_t)(dir * basePwm - yawCorr);
        setRawMotors(pwmL, pwmR, false);
        return true;
    }

    bool isMovingDistance() const { return _distActive; }
    void cancelDistanceMove() { _distActive = false; }

    // Bounded yaw scan to center line under middle sensors
    void startCenterSearch(float maxSpanDeg, float startYawDeg, int8_t initialDir = -1) {
        _centerActive   = true;
        _centerMaxSpan  = fabsf(maxSpanDeg);
        _centerStartYaw = startYawDeg;
        _centerDir      = (initialDir >= 0) ? 1 : -1;
        _centerStartMs  = millis();
    }

    bool stepCenterSearch(const Sensors &sensors, bool &found) {
        found = false;
        if (!_centerActive) return false;

        if (sensors.lineDetected && abs(sensors.irErr) <= CENTER_ERR_TOL) {
            brake();
            _centerActive = false;
            found = true;
            return true;
        }

        if (millis() - _centerStartMs > 2500) {
            stop();
            _centerActive = false;
            return false;
        }

        if (sensors.imuFound && sensors.imuCalibrated) {
            float deltaYaw = sensors.yawDeg - _centerStartYaw;
            if (deltaYaw > _centerMaxSpan)  _centerDir = -1;
            if (deltaYaw < -_centerMaxSpan) _centerDir =  1;
        }

        int16_t pwm = CENTER_SEARCH_PWM;
        setRawMotors((int16_t)(_centerDir * pwm), (int16_t)(-_centerDir * pwm), false);
        return true;
    }

    bool isSearchingCenter() const { return _centerActive; }
    void cancelCenterSearch() { _centerActive = false; }

    void setMotorEnabled(bool en) {
        _motorOn = en;
        if (!en) {
            _turnActive = false;
            _distActive = false;
            _centerActive = false;
            setRawMotors(0, 0, false);
        }
    }
    bool isMotorEnabled() const { return _motorOn; }

private:
    bool _motorOn = true;

    float _integral   = 0.0f;
    float _prevErr    = 0.0f;
    bool  _hasPrevErr = false;
    float _dPrevErr   = 0.0f;
    float _dFilt      = 0.0f;

    bool     _turnActive = false;
    float    _turnTargetYaw = 0.0f;
    uint32_t _turnOnTargetSinceMs = 0;
    uint32_t _turnStartMs = 0;

    bool     _distActive = false;
    float    _distTargetMm = 0.0f;
    bool     _distHoldYaw = false;
    float    _distTargetYaw = 0.0f;
    uint32_t _distOnTargetSinceMs = 0;
    uint32_t _distStartMs = 0;

    bool     _centerActive = false;
    float    _centerMaxSpan = 45.0f;
    float    _centerStartYaw = 0.0f;
    int8_t   _centerDir = -1;
    uint32_t _centerStartMs = 0;

    void driveChannelA(int16_t signedPwm, bool activeBrake) {
        if (signedPwm > 0) {
            digitalWrite(PIN_AIN1, HIGH);
            digitalWrite(PIN_AIN2, LOW);
            ledcWrite(PIN_PWMA, (uint8_t)signedPwm);
        } else if (signedPwm < 0) {
            digitalWrite(PIN_AIN1, LOW);
            digitalWrite(PIN_AIN2, HIGH);
            ledcWrite(PIN_PWMA, (uint8_t)(-signedPwm));
        } else if (activeBrake) {
            digitalWrite(PIN_AIN1, HIGH);
            digitalWrite(PIN_AIN2, HIGH);
            ledcWrite(PIN_PWMA, 255);
        } else {
            digitalWrite(PIN_AIN1, LOW);
            digitalWrite(PIN_AIN2, LOW);
            ledcWrite(PIN_PWMA, 0);
        }
    }

    void driveChannelB(int16_t signedPwm, bool activeBrake) {
        if (signedPwm > 0) {
            digitalWrite(PIN_BIN1, HIGH);
            digitalWrite(PIN_BIN2, LOW);
            ledcWrite(PIN_PWMB, (uint8_t)signedPwm);
        } else if (signedPwm < 0) {
            digitalWrite(PIN_BIN1, LOW);
            digitalWrite(PIN_BIN2, HIGH);
            ledcWrite(PIN_PWMB, (uint8_t)(-signedPwm));
        } else if (activeBrake) {
            digitalWrite(PIN_BIN1, HIGH);
            digitalWrite(PIN_BIN2, HIGH);
            ledcWrite(PIN_PWMB, 255);
        } else {
            digitalWrite(PIN_BIN1, LOW);
            digitalWrite(PIN_BIN2, LOW);
            ledcWrite(PIN_PWMB, 0);
        }
    }
};