#pragma once
#include <Arduino.h>
#include "Config.h"

namespace IRSensor {
    int raw[16];
    int calMin[16];
    int calMax[16];
    int norm[16];          // 0 = Black floor, 1000 = White line
    bool calibrated = false;
    float lastErr = 0.0f;

    inline void init() {
        pinMode(PIN_MUX_S0, OUTPUT);
        pinMode(PIN_MUX_S1, OUTPUT);
        pinMode(PIN_MUX_S2, OUTPUT);
        pinMode(PIN_MUX_S3, OUTPUT);
        // pinMode(PIN_MUX_EN, OUTPUT);
        // digitalWrite(PIN_MUX_EN, LOW);

        analogReadResolution(10);
        analogSetPinAttenuation(PIN_ARC16_SIG, ADC_11db);

        for (int i = 0; i < 16; i++) {
            calMin[i] = 30;
            calMax[i] = 300;
        }
    }

    inline void readRaw() {
        for (int ch = 0; ch < 16; ch++) {
            digitalWrite(PIN_MUX_S0, (ch >> 0) & 1);
            digitalWrite(PIN_MUX_S1, (ch >> 1) & 1);
            digitalWrite(PIN_MUX_S2, (ch >> 2) & 1);
            digitalWrite(PIN_MUX_S3, (ch >> 3) & 1);
            delayMicroseconds(15);
            raw[ch] = analogRead(PIN_ARC16_SIG);
        }
    }

    // 4-second sweep calibration (non-blocking Wi-Fi safe)
    inline void calibrate(uint32_t durationMs = 4000) {
        for (int i = 0; i < 16; i++) {
            calMin[i] = 1023;
            calMax[i] = 0;
        }
        unsigned long t0 = millis();
        while (millis() - t0 < durationMs) {
            readRaw();
            for (int i = 0; i < 16; i++) {
                if (raw[i] < calMin[i]) calMin[i] = raw[i];
                if (raw[i] > calMax[i]) calMax[i] = raw[i];
            }
            digitalWrite(PIN_LED3, (millis() / 100) % 2);
            delay(2);
        }
        digitalWrite(PIN_LED3, LOW);
        calibrated = true;
    }

    // Returns line error: -7500 (Right) to +7500 (Left), 0 = Center
    inline float readLineError(int &activeCount) {
        readRaw();
        long weightedSum = 0;
        long totalSignal = 0;
        activeCount = 0;

        for (int i = 0; i < 16; i++) {
            int span = calMax[i] - calMin[i];
            int val = (span > 25) ? ((raw[i] - calMin[i]) * 1000L) / span : 0;
            val = constrain(val, 0, 1000);
            if (val < 250) val = 0;
            norm[i] = val;

            if (val > 500) activeCount++;
            long weight = (long)((i * 2) - 15) * 500; // CH15=+7500, CH0=-7500
            weightedSum += (long)val * weight;
            totalSignal += val;
        }

        if (totalSignal < 300) {
            return (lastErr >= 0.0f) ? 7500.0f : -7500.0f;
        }
        lastErr = (float)weightedSum / (float)totalSignal;
        return lastErr;
    }
}