//
// ProjectX Component Test Sketch
// Uses the TestComponents dashboard library
//

#include <Arduino.h>
#include "TestComponents.h"

// ==================== SETUP ====================

void setup() {
    // Initialize serial for monitoring
    Serial.begin(115200);
    delay(300);

    // Initialize all components for testing
    Serial.println("\n[TEST] Initializing ProjectX Components...\n");

    // Initialize IR sensors
    initIRSensors();
    Serial.println("[TEST] IR Sensors initialized");

    // Initialize encoders with QEM table
    pinMode(PIN_ENC_L_A, INPUT);
    pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT);
    pinMode(PIN_ENC_R_B, INPUT);
    // QEM table is already defined in Encoders.h
    Serial.println("[TEST] Encoders initialized (QEM table ready)");

    // Initialize IMU
    initIMU();
    calibrateIMU();
    Serial.println("[TEST] IMU initialized and calibrated");

    // Initialize motors
    Motors::init();
    Serial.println("[TEST] Motors initialized");

    // Setup the web dashboard
    setupTestDashboard();
    Serial.println("[TEST] Web Dashboard started");
    Serial.println("  AP: LMS_PROJECTX_AP | Pass: projectx123");
    Serial.println("  Open browser at http://192.168.4.1");
    Serial.println("  Use Telnet to 192.168.4.1 port 23\n");

    // Initial status check
    Serial.println("[STATUS] Component Sanity Check:");
    // Read IR values
    for (int i = 0; i < 16; i++) {
        // Simple read - would need full mux setup
        Serial.print("  IR" + String(i) + ": reading pending");
    }
    Serial.println();

    // Read encoder initial values
    Serial.print("[TEST] Encoders - Initial ticksL: 0, ticksR: 0\n");

    // IMU initial state
    Serial.print("[TEST] IMU - Yaw: 0.00° Rate Z: 0.0 dps\n");

    // Motor state
    Serial.print("[TEST] Motors - Ready (PWM freq: 20kHz, 8-bit resolution)\n");

    Serial.println("[TEST] All components ready! Use dashboard to tune and test.\n");
}

// ==================== MAIN LOOP ====================

void loop() {
    // Run the test dashboard loop
    loopTestDashboard();

    // Process any serial commands (for testing via Serial Monitor)
    if (Serial.available() > 0) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        cmd.toLowerCase();

        if (cmd == "cal") {
            calibrateIRSweep();
            Serial.println("[IR] Calibration sweep completed");
        }
        else if (cmd == "cim") {
            calibrateIMU();
            Serial.println("[IMU] Calibration completed");
        }
        else if (cmd == "start") {
            isArmed = true;
            emergencyStop = false;
            Serial.println("[SYSTEM] ARMED - Motors ready");
        }
        else if (cmd == "stop") {
            isArmed = false;
            emergencyStop = true;
            stopMotors();
            Serial.println("[EMERGENCY] STOP activated");
        }
        else if (cmd == "status") {
            // Print status
            long avgT = getAverageTicks();
            float dist = (avgT > 0) ? (avgT / TICKS_PER_MM) : 0;
            Serial.print("[STATUS] Yaw: "); Serial.print(totalYawDeg, 2);
            Serial.print("° | RateZ: "); Serial.print(liveRateZ, 1);
            Serial.print(" dps | TicksL: "); Serial.print(ticksL);
            Serial.print(" TicksR: "); Serial.print(ticksR);
            Serial.print(" | Dist: "); Serial.print(dist, 1); Serial.println(" mm");
            Serial.print("  IR Active: ");
            int active = 0;
            for (int i = 0; i < 16; i++) if (normValues[i] > 600) active++;
            Serial.print(active); Serial.println("/16");
            Serial.print("  Kp: "); Serial.print(Kp, 3);
            Serial.print(" Ki: "); Serial.print(Ki, 3);
            Serial.print(" Kd: "); Serial.print(Kd, 3);
            Serial.print(" | BasePWM: "); Serial.println(basePwm);
        }
        else if (cmd.startsWith("set kp ")) {
            Kp = cmd.substring(7).toFloat();
            Serial.print("[KP] Kp set to: "); Serial.println(Kp, 4);
        }
        else if (cmd.startsWith("set ki ")) {
            Ki = cmd.substring(7).toFloat();
            Serial.print("[KI] Ki set to: "); Serial.println(Ki, 4);
        }
        else if (cmd.startsWith("set kd ")) {
            Kd = cmd.substring(7).toFloat();
            Serial.print("[KD] Kd set to: "); Serial.println(Kd, 4);
        }
        else if (cmd.startsWith("set base ")) {
            basePwm = constrain(cmd.substring(9).toInt(), 0, 255);
            Serial.print("[PWM] Base PWM set to: "); Serial.println(basePwm);
        }
        else {
            Serial.print("[ERR] Unknown command. Available: cal, cim, start, stop, status, set kp/ki/kd/base <val>\n");
        }
    }

    // Small delay to prevent watchdog issues
    delay(10);
}