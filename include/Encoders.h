#pragma once
#include <Arduino.h>
#include "Config.h"

namespace Encoders {
    volatile long ticksL = 0;
    volatile long ticksR = 0;
    volatile uint8_t prevL = 0;
    volatile uint8_t prevR = 0;

    const int8_t QEM[16] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0
    };

    void IRAM_ATTR isrLeft() {
        uint8_t curr = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
        ticksL += QEM[(prevL << 2) | curr];
        prevL = curr;
    }

    void IRAM_ATTR isrRight() {
        uint8_t curr = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
        ticksR += QEM[(prevR << 2) | curr];
        prevR = curr;
    }

    inline void init() {
        pinMode(PIN_ENC_L_A, INPUT);
        pinMode(PIN_ENC_L_B, INPUT);
        pinMode(PIN_ENC_R_A, INPUT);
        pinMode(PIN_ENC_R_B, INPUT);

        prevL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
        prevR = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);

        attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
        attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeft, CHANGE);
        attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);
        attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRight, CHANGE);
    }

    inline void reset() {
        noInterrupts();
        ticksL = 0;
        ticksR = 0;
        interrupts();
    }

    inline float getDistanceMm() {
        noInterrupts();
        long avg = (labs(ticksL) + labs(ticksR)) / 2;
        interrupts();
        return (float)avg / TICKS_PER_MM;
    }
}