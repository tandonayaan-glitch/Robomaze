// imu_mpu.h - MPU driver (V2 only). Only this file pair talks to the IMU.
// TEMPORARY ASSUMPTION: MPU-6050-compatible 6-axis part (gyro + accelerometer), I2C, mounted flat (Z = up).
// NO magnetometer is assumed. Replace the register access if the real part differs.
#pragma once
#include "sensor_config.h"

bool imuInit();
bool imuReadGyroZ(float& dpsClockwise);   // degrees/second, clockwise (turning right) positive
bool imuReadAccelMagnitudeG(float& g);    // |a| in g (stationary check only - cannot correct yaw)
