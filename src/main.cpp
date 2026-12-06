#include <Arduino.h>
#include "Config.h"
#include "IRSensor.h"
#include "Encoders.h"
#include "IMU.h"
#include "Motors.h"
#include "Dashboard.h"

float integralErr = 0.0f;
float prevErr = 0.0f;

void setup() {
    Serial.begin(115200);
    pinMode(PIN_LED3, OUTPUT);
    pinMode(PIN_KEY3, INPUT_PULLUP);
    digitalWrite(PIN_LED3, LOW);

    IRSensor::init();
    Encoders::init();
    bool imuOk = IMU::init();
    Motors::init();
    Dashboard::init();

    Serial.printf("\n[PROJECTX] Ready | IMU: %s | Open http://192.168.4.1\n",
                  imuOk ? "OK" : "NOT FOUND");
}

void loop() {
    Dashboard::update();
    // IRSensor::readRaw();
    // for (int i = 0; i < 16; i++) {
    //     Serial.printf("%4d ", IRSensor::raw[i]);
    // }
    // Serial.println();
    // delay(200);
    IMU::update();

    // Physical KEY3 toggle (Emergency Stop / Arm)
    if (digitalRead(PIN_KEY3) == LOW) {
        Dashboard::isArmed = !Dashboard::isArmed;
        if (!Dashboard::isArmed) Motors::stop();
        digitalWrite(PIN_LED3, Dashboard::isArmed ? HIGH : LOW);
        Dashboard::lastLog = Dashboard::isArmed ? "KEY3: ARMED" : "KEY3: STOPPED";
        delay(250);
    }

    // 500 Hz Closed-Loop Control
    static unsigned long lastLoopUs = 0;
    unsigned long nowUs = micros();
    if (nowUs - lastLoopUs >= 2000) {
        lastLoopUs = nowUs;

        float err = IRSensor::readLineError(Dashboard::activeIR);
        Dashboard::liveErr = err;

        if (Dashboard::isArmed) {
            integralErr = constrain(integralErr + err, -8000.0f, 8000.0f);
            float deriv = err - prevErr;
            prevErr = err;

            float steer = Dashboard::steerSign * (
                Dashboard::Kp * err +
                Dashboard::Ki * integralErr +
                Dashboard::Kd * deriv
            );
            Dashboard::liveSteer = steer;

            Motors::setSpeeds(Dashboard::basePwm + (int)steer,
                              Dashboard::basePwm - (int)steer);
        } else {
            integralErr = 0.0f;
            prevErr = err;
            Dashboard::liveSteer = 0.0f;
            Motors::stop();
        }
    }
}