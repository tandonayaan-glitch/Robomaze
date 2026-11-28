// sim_world.h - virtual maze, robot kinematics, ultrasonic sensors and gyro for SIMULATION_MODE.
// Nothing here is used when SIMULATION_MODE == 0 (the calls are compiled but never made).
#pragma once
#include "sensor_config.h"

struct SimParams {
  float noiseCm       = 0.6f;    // +/- uniform noise on every ultrasonic reading
  float dropoutProb   = 0.02f;   // probability a reading is invalid
  float spikeProb     = 0.01f;   // probability of a wild reading
  float turnRateErrPct= 0.0f;    // pivot turns faster(+)/slower(-) than calibrated (hurts open-loop V1 turns)
  float gyroBiasDps   = 0.8f;    // constant gyro bias
  float gyroNoiseDps  = 0.3f;    // gyro white noise (uniform +/-)
  float gyroBiasWalk  = 0.001f;  // bias random walk, dps per sqrt(second)
  float steerGain     = 1.0f;    // lateral cm moved per cm travelled per 100% wheel-speed difference
  float robotRadiusCm = 3.0f;    // collision radius
};

SimParams& simParams();
void     simInit(uint8_t mazeIndex, uint32_t seed = 12345);
uint8_t  simMazeCount();
const char* simMazeName(uint8_t i);
bool     simMazeHasGoal(uint8_t i);
void     simAdvance(uint32_t dtMs);          // integrate robot with the currently commanded motor speeds
uint32_t simNowMs();
float    simReadDistance(Dir d);             // cm, -1 = invalid reading
bool     simReadGyroZ(float& dps);           // clockwise-positive deg/s
bool     simGoalReached();
uint16_t simCollisions();
float    simTravelCm();
void     simTruthCell(int& cx, int& cy);     // TEST ONLY: ground-truth cell of the robot
void     simMazeInfo(int& w, int& h);
void     simPose(float& px, float& py, float& pyaw);   // TEST ONLY
bool     simCellOpen(int cx, int cy);
