//
// ProjectX Component Testing Dashboard Header
//

#pragma once

#include <Arduino.h>
#include "Config.h"

// Sensor state externs (defined in TestComponents.cpp)
extern int calMin[16];
extern int calMax[16];
extern int normValues[16];
extern ZoneSignature readZonesIMU();
extern void initIRSensors();
extern void calibrateIRSweep();
extern long getAverageTicks();
extern float getDistanceMm();
extern void updateEncoders();
extern float currentErr;
extern float integralErr;
extern float prevErr;
extern float currentSteer;
extern int basePwm;
extern float Kp;
extern float Ki;
extern float Kd;
extern bool isArmed;
extern bool emergencyStop;
extern float totalYawDeg;
extern float liveRateZ;
extern int lastPwmL;
extern int lastPwmR;

// Function prototypes for the test dashboard
void setupTestDashboard();
void loopTestDashboard();
void onCommandReceived(String cmd);

// Convenience functions
void setMotorSpeeds(int leftSpeed, int rightSpeed);
void stopMotors();