// motor_control.h - motor driver layer + emergency stop (shared by V1 and V2)
#pragma once
#include "sensor_config.h"

void  motorsInit();
void  setMotorSpeeds(float leftPct, float rightPct);  // -100..100 each (trim + reversal applied inside)
void  motorForward(float pct);
void  motorPivot(int8_t sign, float pct);             // sign +1 = clockwise (right), -1 = counter-clockwise
void  motorStop();                                    // normal stop (coast)
void  emergencyStop();                                // immediate stop + latch
bool  emergencyStopLatched();
void  emergencyStopClear();                           // only call from a deliberate reset
float motorCmdLeft();                                 // last commanded values (before trim)
float motorCmdRight();
