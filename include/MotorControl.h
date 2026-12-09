#pragma once
#include <Arduino.h>
#include "Config.h"

class MotorControl {
public:
    int16_t pwmL = 0;
    int16_t pwmR = 0;
    float   pTerm = 0.0f;
    float   iTerm = 0.0f;
    float   dTerm = 0.0f;

    void begin() {
        pinMode(PIN_PWMA, OUTPUT);
        pinMode(PIN_AIN1, OUTPUT);
        pinMode(PIN_AIN2, OUTPUT);
        pinMode(PIN_PWMB, OUTPUT);
        pinMode(PIN_BIN1, OUTPUT);
        pinMode(PIN_BIN2, OUTPUT);
        stop();
    }

    void setEnabled(bool en) {
        _enabled = en;
        if (!en) stop();
    }

    void stop() {
        pwmL = 0;
        pwmR = 0;
        digitalWrite(PIN_AIN1, LOW);
        digitalWrite(PIN_AIN2, LOW);
        analogWrite(PIN_PWMA, 0);
        digitalWrite(PIN_BIN1, LOW);
        digitalWrite(PIN_BIN2, LOW);
        analogWrite(PIN_PWMB, 0);
    }

    void setMotors(int leftSpeed, int rightSpeed) {
        if (!_enabled) {
            stop();
            return;
        }
        leftSpeed  = constrain(leftSpeed,  -255, 255);
        rightSpeed = constrain(rightSpeed, -255, 255);
        pwmL = (int16_t)leftSpeed;
        pwmR = (int16_t)rightSpeed;

        driveOne(PIN_AIN1, PIN_AIN2, PIN_PWMA, leftSpeed  * LEFT_MOTOR_DIR);
        driveOne(PIN_BIN1, PIN_BIN2, PIN_PWMB, rightSpeed * RIGHT_MOTOR_DIR);
    }

    // ---------- LINE PID CONTROLLER ----------
    void resetPID() {
        _integral = 0.0f;
        _lastErr  = 0.0f;
        _dFilt    = 0.0f;
        pTerm = iTerm = dTerm = 0.0f;
    }

    void stepLinePID(int16_t error, float dtSec, const BotParams &p) {
        if (!_enabled) { stop(); return; }

        // Normalize dt to 4ms reference so DEFAULT_KD (0.180) scale stays intuitive
        float dtRef = max(dtSec / 0.004f, 0.25f);

        pTerm = p.kp * (float)error;

        _integral = constrain(_integral + ((float)error * dtSec), -2500.0f, 2500.0f);
        iTerm = p.ki * _integral;

        float rawD = p.kd * (((float)error - _lastErr) / dtRef);
        _dFilt = 0.65f * _dFilt + 0.35f * rawD;
        dTerm = _dFilt;
        _lastErr = (float)error;

        float corr = pTerm + iTerm + dTerm;
        int left  = constrain((int)roundf(p.basePwm + corr), -p.maxPwm, p.maxPwm);
        int right = constrain((int)roundf(p.basePwm - corr), -p.maxPwm, p.maxPwm);
        setMotors(left, right);
    }

    // ---------- PRECISION IMU TURN CONTROLLER ----------
    void startTurn(float currentYaw, float deltaDeg, int maxPwm = TURN_TEST_MAX_PWM) {
        _targetYaw    = currentYaw + deltaDeg;
        _turnMaxPwm   = maxPwm;
        _actionStartMs = millis();
        _settleStartMs = 0;
    }

    float getTargetYaw() const { return _targetYaw; }

    // Returns true when settled or timed out (4.0s)
    bool stepTurn(float currentYaw, float gyroZ_dps, bool &timedOut) {
        timedOut = false;
        if (!_enabled) { stop(); return true; }

        if (millis() - _actionStartMs > 4000) {
            stop();
            timedOut = true;
            return true;
        }

        float err = _targetYaw - currentYaw;
        if (fabsf(err) <= 1.2f && fabsf(gyroZ_dps) < 15.0f) {
            stop();
            if (_settleStartMs == 0) _settleStartMs = millis();
            if (millis() - _settleStartMs >= 70) return true;
            return false;
        }
        _settleStartMs = 0;

        // PD on angle with gyro rate damping
        float cmd = (err * 2.4f) - (gyroZ_dps * 0.14f);
        int pwm = constrain((int)roundf(cmd), -_turnMaxPwm, _turnMaxPwm);

        // N20 stiction boost when close to target
        if (abs(pwm) < 62 && fabsf(err) > 1.2f) {
            pwm = (err > 0.0f) ? 62 : -62;
        }

        // +err (turn right) => Left forward (+), Right reverse (-)
        setMotors(pwm, -pwm);
        return false;
    }

    // ---------- PRECISION ENCODER DISTANCE CONTROLLER ----------
    void startDist(float targetMm, float currentYaw, int maxPwm = DIST_TEST_PWM) {
        _targetDistMm  = targetMm;
        _holdYaw       = currentYaw;
        _distMaxPwm    = maxPwm;
        _actionStartMs = millis();
        _settleStartMs = 0;
    }

    float getTargetDist() const { return _targetDistMm; }

    // Returns true when settled or timed out (5.0s)
    bool stepDist(float currentDistMm, float currentYaw, bool useYawHold, bool &timedOut) {
        timedOut = false;
        if (!_enabled) { stop(); return true; }

        if (millis() - _actionStartMs > 5000) {
            stop();
            timedOut = true;
            return true;
        }

        float err = _targetDistMm - currentDistMm;
        if (fabsf(err) <= 0.8f) {
            stop();
            if (_settleStartMs == 0) _settleStartMs = millis();
            if (millis() - _settleStartMs >= 70) return true;
            return false;
        }
        _settleStartMs = 0;

        float base = constrain(err * 5.5f, -(float)_distMaxPwm, (float)_distMaxPwm);
        if (fabsf(base) < 60.0f) base = (err > 0.0f) ? 60.0f : -60.0f;

        float yawCorr = 0.0f;
        if (useYawHold) {
            yawCorr = constrain((_holdYaw - currentYaw) * 2.5f, -35.0f, 35.0f);
        }

        setMotors((int)roundf(base + yawCorr), (int)roundf(base - yawCorr));
        return false;
    }

private:
    bool  _enabled = true;
    float _integral = 0.0f;
    float _lastErr  = 0.0f;
    float _dFilt    = 0.0f;

    float    _targetYaw = 0.0f;
    int      _turnMaxPwm = TURN_TEST_MAX_PWM;
    float    _targetDistMm = 0.0f;
    float    _holdYaw = 0.0f;
    int      _distMaxPwm = DIST_TEST_PWM;
    uint32_t _actionStartMs = 0;
    uint32_t _settleStartMs = 0;

    void driveOne(int in1, int in2, int pwmPin, int speed) {
        if (speed > 0) {
            digitalWrite(in1, HIGH);
            digitalWrite(in2, LOW);
            analogWrite(pwmPin, speed);
        } else if (speed < 0) {
            digitalWrite(in1, LOW);
            digitalWrite(in2, HIGH);
            analogWrite(pwmPin, -speed);
        } else {
            digitalWrite(in1, LOW);
            digitalWrite(in2, LOW);
            analogWrite(pwmPin, 0);
        }
    }
};