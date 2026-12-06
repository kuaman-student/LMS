#pragma once
#include <Arduino.h>
#include "Config.h"

namespace Motors {
    int pwmL = 0;
    int pwmR = 0;

    inline void init() {
        pinMode(PIN_AIN1, OUTPUT);
        pinMode(PIN_AIN2, OUTPUT);
        pinMode(PIN_BIN1, OUTPUT);
        pinMode(PIN_BIN2, OUTPUT);

        ledcAttach(PIN_PWMA, 20000, 8);
        ledcAttach(PIN_PWMB, 20000, 8);

        digitalWrite(PIN_AIN1, HIGH);
        digitalWrite(PIN_AIN2, HIGH);
        digitalWrite(PIN_BIN1, HIGH);
        digitalWrite(PIN_BIN2, HIGH);
        ledcWrite(PIN_PWMA, 0);
        ledcWrite(PIN_PWMB, 0);
    }

    inline void setSpeeds(int left, int right) {
        pwmL = constrain(left, -255, 255);
        pwmR = constrain(right, -255, 255);

        if (pwmL > 0) {
            digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW);
            ledcWrite(PIN_PWMA, pwmL);
        } else if (pwmL < 0) {
            digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, HIGH);
            ledcWrite(PIN_PWMA, -pwmL);
        } else {
            digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH);
            ledcWrite(PIN_PWMA, 0);
        }

        if (pwmR > 0) {
            digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW);
            ledcWrite(PIN_PWMB, pwmR);
        } else if (pwmR < 0) {
            digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, HIGH);
            ledcWrite(PIN_PWMB, -pwmR);
        } else {
            digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH);
            ledcWrite(PIN_PWMB, 0);
        }
    }

    inline void stop() {
        setSpeeds(0, 0);
    }
}