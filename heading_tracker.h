// heading_tracker.h - gyro calibration, heading integration, 90-degree snapping, closed-loop turns (V2)
//
// Heading is an UNWRAPPED angle in degrees, 0 = the robot's start orientation, clockwise (right turns) positive.
// Fusion note: an accelerometer cannot observe yaw (gravity is vertical) and no magnetometer is assumed, so
// accelerometer/magnetometer fusion is NOT used for heading. Drift is limited instead by (a) bias calibration at
// start, (b) zero-rate updates every time the robot is stopped, (c) snapping to the nearest 90 degrees at
// nodes/after turns (assumes an orthogonal maze), and (d) reporting accumulated corrections.
#pragma once
#include "sensor_config.h"

enum TurnClass : uint8_t { TURN_OTHER = 0, TURN_ABOUT_90 = 1, TURN_ABOUT_180 = 2 };
struct TurnRecord {
  float prevDeg, newDeg, rotationDeg;   // rotationDeg is signed: + clockwise
  int8_t dir;                           // +1 right/clockwise requested, -1 left
  TurnClass cls;
  bool ok;
};

bool  headingCalibrate();               // stationary robot; false if the gyro is unusable/noisy
void  headingUpdate();                  // integrate one gyro sample (hooked into delayMs via platformSetTickHook)
void  headingZeroRateUpdate();          // call while stopped: refine the bias
float headingDeg();
uint8_t headingQuadrant();              // nearest 90 degrees, 0..3 relative to start (0=start direction, 1=right of it...)
bool  headingSnap();                    // snap to nearest 90 if within tolerance; updates confidence + drift stats
bool  headingConfident();
float headingLastSnapErrorDeg();
float headingDriftTotalDeg();           // sum of all snap corrections (signed)
float headingBiasDps();
bool  headingTurn(int8_t sign, float targetDeg, TurnRecord& rec);   // closed-loop pivot (blocking)
const TurnRecord& headingLastTurn();
