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
        leftSpeed  = constrain(leftSpeed,  -255, 255);
        rightSpeed = constrain(rightSpeed, -255, 255);
        pwmL = (int16_t)leftSpeed;
        pwmR = (int16_t)rightSpeed;
        driveOne(PIN_AIN1, PIN_AIN2, PIN_PWMA, leftSpeed  * LEFT_MOTOR_DIR);
        driveOne(PIN_BIN1, PIN_BIN2, PIN_PWMB, rightSpeed * RIGHT_MOTOR_DIR);
    }

    void resetPID() {
        _integral    = 0.0f;
        _lastErr     = 0.0f;
        _dFilt       = 0.0f;
        _velIntegral = 0.0f;
        _lastGyroErr = 0.0f;
        _rampedPwm   = 0.0f;
        pTerm = iTerm = dTerm = 0.0f;
    }

    // ---------- NORMAL PID OR CASCADE PID (IR + IMU GYRO + ENCODER VELOCITY) ----------
    void stepFollowLine(int16_t error, float dtSec, int16_t targetBasePwm,
                        const BotParams &p, float gyroZ_dps, float velAvg_mms) {
        // Slew-rate limit on base speed to prevent wheel slip on sprint accel/brake
        float stepLimit = 180.0f * dtSec;
        if (_rampedPwm < targetBasePwm) _rampedPwm = min((float)targetBasePwm, _rampedPwm + stepLimit);
        else                            _rampedPwm = max((float)targetBasePwm, _rampedPwm - (stepLimit * 1.6f));

        float dtRef = max(dtSec / 0.004f, 0.25f);

        // Outer Loop (IR Position PID)
        pTerm = p.kp * (float)error;
        _integral = constrain(_integral + ((float)error * dtSec), -2500.0f, 2500.0f);
        iTerm = p.ki * _integral;
        float rawD = p.kd * (((float)error - _lastErr) / dtRef);
        _dFilt = (0.65f * _dFilt) + (0.35f * rawD);
        dTerm = _dFilt;
        _lastErr = (float)error;

        float outerOut = pTerm + iTerm + dTerm;
        float baseCmd  = _rampedPwm;
        float turnCmd  = outerOut;

        if (p.pidMode == PID_CASCADE) {
            // Inner Loop A: IMU Gyro Z Angular Rate Controller
            float targetOmega = outerOut / max(CASCADE_OMEGA_SCALE, 0.01f);
            float gyroErr     = targetOmega - gyroZ_dps;
            float gyroD       = (gyroErr - _lastGyroErr) / dtRef;
            _lastGyroErr      = gyroErr;
            turnCmd = (CASCADE_GYRO_KP * gyroErr) + (CASCADE_GYRO_KD * gyroD);

            // Inner Loop B: Encoder Velocity PI (Battery-voltage independent speed)
            float targetVel = _rampedPwm * PWM_TO_MMS_GAIN;
            float velErr    = targetVel - velAvg_mms;
            _velIntegral    = constrain(_velIntegral + (velErr * dtSec), -400.0f, 400.0f);
            float velCorr   = (CASCADE_VEL_KP * velErr) + (CASCADE_VEL_KI * _velIntegral);
            baseCmd         = constrain(_rampedPwm + velCorr, 45.0f, (float)p.maxPwm);
        }

        int left  = constrain((int)roundf(baseCmd + turnCmd), -p.maxPwm, p.maxPwm);
        int right = constrain((int)roundf(baseCmd - turnCmd), -p.maxPwm, p.maxPwm);
        setMotors(left, right);
    }

    // ---------- PRECISION IMU TURN (WITH OPTIONAL IR LINE-SNAP EXIT) ----------
    void startTurn(float currentYaw, float deltaDeg, int maxPwm = TURN_MAX_PWM,
                   uint32_t timeoutMs = 4500, bool allowLineSnap = false) {
        _startYaw      = currentYaw;
        _targetYaw     = currentYaw + deltaDeg;
        _turnDelta     = deltaDeg;
        _turnMaxPwm    = maxPwm;
        _turnTimeoutMs = timeoutMs;
        _allowSnap     = allowLineSnap;
        _actionStartMs = millis();
        _settleStartMs = 0;
    }

    bool stepTurn(float currentYaw, float gyroZ_dps, bool centerLineSeen, bool &timedOut) {
        timedOut = false;
        if (millis() - _actionStartMs > _turnTimeoutMs) {
            stop();
            timedOut = true;
            return true;
        }

        float turned    = fabsf(currentYaw - _startYaw);
        float targetAbs = fabsf(_turnDelta);

        // IR Line-Snap: once past 74% of 90/180 deg turn, lock onto white line immediately
        if (_allowSnap && targetAbs >= 80.0f && targetAbs <= 190.0f) {
            if (turned >= (targetAbs * 0.74f) && centerLineSeen) {
                stop();
                return true;
            }
        }

        float err = _targetYaw - currentYaw;
        if (fabsf(err) <= 1.5f && fabsf(gyroZ_dps) < 18.0f) {
            stop();
            if (_settleStartMs == 0) _settleStartMs = millis();
            if (millis() - _settleStartMs >= 55) return true;
            return false;
        }
        _settleStartMs = 0;

        float cmd = (err * 2.4f) - (gyroZ_dps * 0.14f);
        int pwm = constrain((int)roundf(cmd), -_turnMaxPwm, _turnMaxPwm);
        if (abs(pwm) < 62 && fabsf(err) > 1.5f) {
            pwm = (err > 0.0f) ? 62 : -62;
        }

        setMotors(pwm, -pwm);
        return false;
    }

    // ---------- STRAIGHT CREEP WITH YAW HOLD ----------
    void driveCreep(int pwm, float holdYaw, float currentYaw) {
        float corr = constrain((holdYaw - currentYaw) * 2.5f, -30.0f, 30.0f);
        setMotors((int)roundf(pwm + corr), (int)roundf(pwm - corr));
    }

private:
    float    _integral    = 0.0f;
    float    _lastErr     = 0.0f;
    float    _dFilt       = 0.0f;
    float    _velIntegral = 0.0f;
    float    _lastGyroErr = 0.0f;
    float    _rampedPwm   = 0.0f;

    float    _startYaw      = 0.0f;
    float    _targetYaw     = 0.0f;
    float    _turnDelta     = 0.0f;
    int      _turnMaxPwm    = TURN_MAX_PWM;
    uint32_t _turnTimeoutMs = 4500;
    bool     _allowSnap     = false;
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