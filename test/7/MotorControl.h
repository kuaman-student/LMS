#pragma once
#include <Arduino.h>
#include "Config.h"

enum MoveResult   : uint8_t { MOVE_RUNNING, MOVE_OK, MOVE_TIMEOUT, MOVE_WRONG_DIR, MOVE_NO_MOTION };
enum CenterResult : uint8_t { CENTER_RUNNING, CENTER_OK, CENTER_FAILED, CENTER_WRONG_DIR };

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

    // Freewheel stop (idle)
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

    // Active TB6612FNG Short-Brake (kills coasting overshoot)
    void brake() {
        pwmL = 0;
        pwmR = 0;
        digitalWrite(PIN_AIN1, HIGH);
        digitalWrite(PIN_AIN2, HIGH);
        analogWrite(PIN_PWMA, 0);
        digitalWrite(PIN_BIN1, HIGH);
        digitalWrite(PIN_BIN2, HIGH);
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

    // ==================== 1. BASIC LINE PID ====================
    void resetPID() {
        _integral = 0.0f;
        _lastErr  = 0.0f;
        _dFilt    = 0.0f;
        pTerm = iTerm = dTerm = 0.0f;
    }

    void stepLinePID(int16_t error, float dtSec, const BotParams &p) {
        if (!_enabled) { stop(); return; }

        float dtRef = max(dtSec / 0.004f, 0.25f); // normalized to 250 Hz

        pTerm = p.kp * (float)error;

        if (p.ki > 0.0f) {
            _integral = constrain(_integral + ((float)error * dtSec), -3000.0f, 3000.0f);
            iTerm = p.ki * _integral;
        } else {
            _integral = 0.0f;
            iTerm = 0.0f;
        }

        float rawD = p.kd * (((float)error - _lastErr) / dtRef);
        _dFilt = 0.60f * _dFilt + 0.40f * rawD;
        dTerm = _dFilt;
        _lastErr = (float)error;

        float corr = pTerm + iTerm + dTerm;
        int left  = constrain((int)roundf(p.basePwm + corr), -p.maxPwm, p.maxPwm);
        int right = constrain((int)roundf(p.basePwm - corr), -p.maxPwm, p.maxPwm);
        setMotors(left, right);
    }

    // ==================== 2. IMU TURN (gyro rate closed-loop) ====================
    void startTurn(float currentYaw, float deltaDeg, uint32_t timeoutMs = 6000) {
        _startYaw      = currentYaw;
        _targetYaw     = currentYaw + deltaDeg;
        _turnDelta     = deltaDeg;
        _turnTimeoutMs = timeoutMs;
        beginMove();
    }

    float getTargetYaw() const { return _targetYaw; }
    float getStartYaw() const { return _startYaw; }

    // spinOnly = true -> constant speed sweep (IR calib), no settling at the end
    MoveResult stepTurn(float currentYaw, float gyroZ_dps, float dtSec, bool spinOnly = false) {
        if (!_enabled) { stop(); return MOVE_TIMEOUT; }
        uint32_t elapsed = millis() - _actionStartMs;
        float progress = (currentYaw - _startYaw) * (_turnDelta >= 0.0f ? 1.0f : -1.0f);

        if (elapsed > _turnTimeoutMs) { brake(); return MOVE_TIMEOUT; }
        if (progress < -20.0f)        { brake(); return MOVE_WRONG_DIR; }
        if (elapsed > 1500 && fabsf(progress) < 5.0f && fabsf(_turnDelta) > 10.0f) {
            brake(); return MOVE_NO_MOTION;
        }

        float err = _targetYaw - currentYaw;
        float want;
        if (spinOnly) {
            if (progress >= fabsf(_turnDelta)) { brake(); return MOVE_OK; }
            want = (_turnDelta > 0.0f) ? IR_CALIB_RATE_DPS : -IR_CALIB_RATE_DPS;
        } else {
            if (fabsf(err) <= TURN_TOL_DEG) {
                brake();
                _integ = 0.0f;
                if (fabsf(gyroZ_dps) > 12.0f) _settleStartMs = 0;
                else if (_settleStartMs == 0) _settleStartMs = millis();
                else if (millis() - _settleStartMs >= 100) return MOVE_OK;
                return MOVE_RUNNING;
            }
            _settleStartMs = 0;
            want = constrain(err * 4.0f, -TURN_MAX_RATE_DPS, TURN_MAX_RATE_DPS);
            if (fabsf(want) < TURN_MIN_RATE_DPS) want = (err > 0.0f) ? TURN_MIN_RATE_DPS : -TURN_MIN_RATE_DPS;
        }

        int pwm = ratePwm(want, gyroZ_dps, dtSec, TURN_FF_PWM, 0.25f, 1.5f, TURN_MAX_PWM);
        setMotors(pwm, -pwm);
        return MOVE_RUNNING;
    }

    // ==================== 3. ENCODER DISTANCE (velocity closed-loop) ====================
    void startDist(float targetMm, float currentYaw) {
        _targetDistMm = targetMm;
        _holdYaw      = currentYaw;
        _distTimeoutMs = 3000 + (uint32_t)(fabsf(targetMm) * 15.0f);
        beginMove();
    }

    float getTargetDist() const { return _targetDistMm; }

    MoveResult stepDist(float currentDistMm, float distL, float distR,
                        float velAvg_mms, float currentYaw, bool useYawHold, float dtSec) {
        if (!_enabled) { stop(); return MOVE_TIMEOUT; }
        if (fabsf(_targetDistMm) < 0.5f) { stop(); return MOVE_OK; }
        uint32_t elapsed = millis() - _actionStartMs;

        if (elapsed > _distTimeoutMs) { brake(); return MOVE_TIMEOUT; }
        if (elapsed > 1200 && fabsf(_targetDistMm) > 10.0f &&
            (fabsf(distL) < 2.0f || fabsf(distR) < 2.0f)) {
            brake(); return MOVE_NO_MOTION;
        }

        float err = _targetDistMm - currentDistMm;
        if (fabsf(err) <= DIST_TOL_MM) {
            brake();
            _integ = 0.0f;
            if (fabsf(velAvg_mms) > 20.0f) _settleStartMs = 0;
            else if (_settleStartMs == 0) _settleStartMs = millis();
            else if (millis() - _settleStartMs >= 100) return MOVE_OK;
            return MOVE_RUNNING;
        }
        _settleStartMs = 0;

        float want = constrain(err * 4.0f, -DIST_MAX_VEL, DIST_MAX_VEL);
        if (fabsf(want) < DIST_MIN_VEL) want = (err > 0.0f) ? DIST_MIN_VEL : -DIST_MIN_VEL;
        int base = ratePwm(want, velAvg_mms, dtSec, DIST_FF_PWM, 0.20f, 1.2f, DIST_MAX_PWM);

        float corr = useYawHold ? (_holdYaw - currentYaw) * 3.0f : (distR - distL) * 3.0f;
        corr = constrain(corr, -35.0f, 35.0f);

        setMotors((int)roundf(base + corr), (int)roundf(base - corr));
        return MOVE_RUNNING;
    }

    // ==================== 4. SEARCH (UP TO 360 DEG) + CENTER ON LINE ====================
    void startCenterLine(float currentYaw, bool lineDetected, bool useImu,
                         float searchSpanDeg = 360.0f, int firstDir = 1) {
        beginMove();
        _lossStartMs       = 0;
        _searchBrakeUntil  = 0;
        _searching         = !lineDetected;
        _searchUseImu      = useImu;
        _searchStartYaw    = currentYaw;
        _searchSpanDeg     = searchSpanDeg;
        _searchDir         = (firstDir >= 0) ? 1 : -1;
        _searchLeg         = 0;
        _searchLegStartYaw = currentYaw;
    }

    CenterResult stepCenterLine(bool lineDetected, int16_t irErr,
                                float currentYaw, float gyroZ_dps,
                                bool useImu, float dtSec,
                                const char *&failReason) {
        failReason = nullptr;
        if (!_enabled) {
            stop();
            failReason = "Motors disabled";
            return CENTER_FAILED;
        }

        // Phase A: No line initially -> spin up to 360 deg (or bounded ±span) until any sensor sees the line
        if (_searching) {
            if (lineDetected) {
                _searching        = false;
                _actionStartMs    = millis();
                _settleStartMs    = 0;
                _lossStartMs      = 0;
                _integ            = 0.0f;
                _searchBrakeUntil = millis() + 60; // kill spin momentum before centering
                brake();
                return CENTER_RUNNING;
            }

            if (_searchSpanDeg < 360.0f) {
                if (_searchUseImu) {
                    float legProg = (currentYaw - _searchLegStartYaw) * (float)_searchDir;
                    if (legProg < -20.0f) {
                        brake();
                        return CENTER_WRONG_DIR;
                    }
                    if (millis() - _actionStartMs > 5000) {
                        brake();
                        failReason = "No line found (timeout)";
                        return CENTER_FAILED;
                    }
                    float offset = (currentYaw - _searchStartYaw) * (float)_searchDir;
                    if (offset >= _searchSpanDeg) {
                        if (_searchLeg == 0) {
                            _searchLeg         = 1;
                            _searchDir         = -_searchDir;
                            _searchLegStartYaw = currentYaw;
                            _integ             = 0.0f;
                            brake();
                            return CENTER_RUNNING;
                        } else {
                            brake();
                            failReason = "No line in bounded search";
                            return CENTER_FAILED;
                        }
                    }
                    int pwm = ratePwm((float)_searchDir * CENTER_SEARCH_RATE_DPS, gyroZ_dps, dtSec,
                                      TURN_FF_PWM, 0.25f, 1.5f, TURN_MAX_PWM);
                    setMotors(pwm, -pwm);
                } else {
                    uint32_t elapsed = millis() - _actionStartMs;
                    if (_searchLeg == 0 && elapsed > 500) {
                        _searchLeg     = 1;
                        _searchDir     = -_searchDir;
                        _actionStartMs = millis();
                        brake();
                        return CENTER_RUNNING;
                    }
                    if (_searchLeg == 1 && elapsed > 1000) {
                        brake();
                        failReason = "No line in bounded search";
                        return CENTER_FAILED;
                    }
                    int pwm = _searchDir * CENTER_SEARCH_PWM;
                    setMotors(pwm, -pwm);
                }
                return CENTER_RUNNING;
            }

            if (_searchUseImu) {
                float progress = currentYaw - _searchStartYaw;
                if (progress < -20.0f) {
                    brake();
                    return CENTER_WRONG_DIR;
                }
                if (progress >= 360.0f) {
                    brake();
                    failReason = "No line found in 360 deg";
                    return CENTER_FAILED;
                }
                if (millis() - _actionStartMs > 7000) {
                    brake();
                    failReason = "No line found (timeout)";
                    return CENTER_FAILED;
                }
                // Full TURN_MAX_PWM headroom so wheels always break static friction
                int pwm = ratePwm(CENTER_SEARCH_RATE_DPS, gyroZ_dps, dtSec,
                                  TURN_FF_PWM, 0.25f, 1.5f, TURN_MAX_PWM);
                setMotors(pwm, -pwm);
            } else {
                // Fallback when IMU is disabled: fixed spin for ~1 full turn
                if (millis() - _actionStartMs > 3800) {
                    brake();
                    failReason = "No line found in 360 spin";
                    return CENTER_FAILED;
                }
                setMotors(CENTER_SEARCH_PWM, -CENTER_SEARCH_PWM);
            }
            return CENTER_RUNNING;
        }

        // Brief active brake right after catching the line during 360 search
        if (millis() < _searchBrakeUntil) {
            brake();
            return CENTER_RUNNING;
        }

        // Phase B: Line detected -> rotate in place to center on sensors 3 & 4
        if (millis() - _actionStartMs > 3500) {
            brake();
            failReason = "Center timeout";
            return CENTER_FAILED;
        }

        if (!lineDetected) {
            if (_lossStartMs == 0) _lossStartMs = millis();
            if (millis() - _lossStartMs >= 250) {
                brake();
                failReason = "Line lost while centering";
                return CENTER_FAILED;
            }
            // Gently nudge back toward the side where the line was last seen
            int dir = (irErr >= 0) ? 1 : -1;
            int pwm = useImu
                          ? ratePwm(dir * 45.0f, gyroZ_dps, dtSec, TURN_FF_PWM, 0.25f, 1.5f, TURN_MAX_PWM)
                          : (dir * CENTER_MIN_PWM);
            setMotors(pwm, -pwm);
            return CENTER_RUNNING;
        }
        _lossStartMs = 0;

        // Centered on sensors 3 & 4
        if (abs(irErr) <= 160 && (!useImu || fabsf(gyroZ_dps) < 20.0f)) {
            brake();
            _integ = 0.0f;
            if (_settleStartMs == 0) _settleStartMs = millis();
            if (millis() - _settleStartMs >= 80) return CENTER_OK;
            return CENTER_RUNNING;
        }
        _settleStartMs = 0;

        // Rotate toward line (irErr > 0 -> line on right -> rotate clockwise / right)
        int pwm;
        if (useImu) {
            float want = constrain((float)irErr * 0.055f, -130.0f, 130.0f);
            if (fabsf(want) < 35.0f) want = (irErr > 0) ? 35.0f : -35.0f;
            pwm = ratePwm(want, gyroZ_dps, dtSec, TURN_FF_PWM, 0.25f, 1.5f, TURN_MAX_PWM);
        } else {
            pwm = constrain((int)roundf((float)irErr * 0.045f), -CENTER_MAX_PWM, CENTER_MAX_PWM);
            if (abs(pwm) < CENTER_MIN_PWM) pwm = (irErr > 0) ? CENTER_MIN_PWM : -CENTER_MIN_PWM;
        }

        setMotors(pwm, -pwm);
        return CENTER_RUNNING;
    }

private:
    bool  _enabled = true;
    float _integral = 0.0f;
    float _lastErr  = 0.0f;
    float _dFilt    = 0.0f;

    float    _startYaw = 0.0f;
    float    _targetYaw = 0.0f;
    float    _turnDelta = 0.0f;
    uint32_t _turnTimeoutMs = 6000;

    float    _targetDistMm = 0.0f;
    float    _holdYaw = 0.0f;
    uint32_t _distTimeoutMs = 6000;

    float    _integ = 0.0f;
    float    _lastWant = 0.0f;

    bool     _searching = false;
    bool     _searchUseImu = false;
    float    _searchStartYaw = 0.0f;
    uint32_t _searchBrakeUntil = 0;
    float    _searchSpanDeg = 360.0f;
    int      _searchDir = 1;
    uint8_t  _searchLeg = 0;
    float    _searchLegStartYaw = 0.0f;

    uint32_t _actionStartMs = 0;
    uint32_t _settleStartMs = 0;
    uint32_t _lossStartMs   = 0;

    void beginMove() {
        _actionStartMs = millis();
        _settleStartMs = 0;
        _integ = 0.0f;
        _lastWant = 0.0f;
    }

    // FF + P + I on speed: if the wheels stall, PWM keeps rising until they move
    int ratePwm(float want, float actual, float dtSec, int ff, float kp, float ki, int maxPwm) {
        if (want * _lastWant < 0.0f) _integ = 0.0f; // direction reversed
        _lastWant = want;
        float e = want - actual;
        _integ = constrain(_integ + ki * e * dtSec, -(float)maxPwm, (float)maxPwm);
        float out = (want > 0.0f ? ff : -ff) + kp * e + _integ;
        return constrain((int)roundf(out), -maxPwm, maxPwm);
    }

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
