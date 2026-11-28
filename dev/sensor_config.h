// =============================================================================
//  sensor_config.h  -  SHARED hardware + sensor configuration
//  Used by BOTH navigation algorithms (maze_original = V1, maze_smart = V2).
//
//  *** EVERY PIN BELOW IS A DUMMY PLACEHOLDER. Replace with the real wiring. ***
//  Nothing else in the project contains a pin number.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <stdint.h>

// ----------------------------- BUILD SWITCHES --------------------------------
#ifndef SIMULATION_MODE
#define SIMULATION_MODE 1      // 1 = virtual maze + virtual sensors, no hardware touched
#endif
#ifndef NAV_ALGORITHM
#define NAV_ALGORITHM 1        // 1 = ORIGINAL (maze_original), 2 = SMART (maze_smart)
#endif
#ifndef REAR_SENSOR_INSTALLED
#define REAR_SENSOR_INSTALLED 0
#endif
#ifndef NAV_PREFER_LEFT
#define NAV_PREFER_LEFT 0      // 0 = right-hand preference (default), 1 = left-hand
#endif
#ifndef SERIAL_BAUD
#define SERIAL_BAUD 115200
#endif

// ----------------------------- BASIC TYPES -----------------------------------
enum Dir : uint8_t { DIR_FRONT = 0, DIR_LEFT = 1, DIR_RIGHT = 2, DIR_BACK = 3, DIR_COUNT = 4 };
enum WallState : uint8_t { WS_UNKNOWN = 0, WS_WALL = 1, WS_OPEN = 2 };

// ----------------------------- DUMMY PINS ------------------------------------
// Motor driver (TEMPORARY ASSUMPTION: generic dual H-bridge, 2 direction pins + 1 PWM pin per motor)
static const uint8_t PIN_LEFT_MOTOR_DIR_A  = 4;   // DUMMY
static const uint8_t PIN_LEFT_MOTOR_DIR_B  = 5;   // DUMMY
static const uint8_t PIN_LEFT_MOTOR_PWM    = 3;   // DUMMY (must be a PWM-capable pin)
static const uint8_t PIN_RIGHT_MOTOR_DIR_A = 7;   // DUMMY
static const uint8_t PIN_RIGHT_MOTOR_DIR_B = 8;   // DUMMY
static const uint8_t PIN_RIGHT_MOTOR_PWM   = 6;   // DUMMY (must be a PWM-capable pin)

// Distance sensors (TEMPORARY ASSUMPTION: 2-wire trigger/echo ultrasonic modules)
static const uint8_t PIN_FRONT_TRIG = 22;  // DUMMY
static const uint8_t PIN_FRONT_ECHO = 23;  // DUMMY
static const uint8_t PIN_LEFT_TRIG  = 24;  // DUMMY
static const uint8_t PIN_LEFT_ECHO  = 25;  // DUMMY
static const uint8_t PIN_RIGHT_TRIG = 26;  // DUMMY
static const uint8_t PIN_RIGHT_ECHO = 27;  // DUMMY
static const uint8_t PIN_REAR_TRIG  = 28;  // DUMMY (only used if REAR_SENSOR_INSTALLED)
static const uint8_t PIN_REAR_ECHO  = 29;  // DUMMY

// Manual emergency-stop push button (active LOW, internal pull-up)
static const uint8_t PIN_ESTOP_BUTTON = 2; // DUMMY

// MPU / IMU (used by V2 only). TEMPORARY ASSUMPTION: MPU-6050-compatible, I2C, address 0x68.
// I2C pins are the board's default Wire pins - not set here.
static const uint8_t IMU_I2C_ADDRESS   = 0x68;  // DUMMY / assumption
static const int8_t  IMU_YAW_AXIS_SIGN = +1;    // +1 or -1: make "turning right (clockwise)" read positive
// (assumes the chip is mounted flat so its Z axis is vertical; change imu_mpu.cpp if not)

// ----------------------------- SENSOR TABLE ----------------------------------
struct SensorCfg {
  uint8_t trigPin, echoPin;
  bool    installed;
  float   wallCm;   // front/rear: "blocked" when <= wallCm.  sides: "wall" when <= wallCm
  float   openCm;   // sides only: "open" when >= openCm. Between wallCm and openCm = hysteresis band
  float   hystCm;   // front/rear only: blocked -> clear needs > wallCm + hystCm
};
// EXAMPLE VALUES - tune after real hardware is known.
static const SensorCfg SENSOR_CFG[DIR_COUNT] = {
  { PIN_FRONT_TRIG, PIN_FRONT_ECHO, true,  15.0f,  0.0f, 3.0f },   // FRONT
  { PIN_LEFT_TRIG,  PIN_LEFT_ECHO,  true,  12.0f, 22.0f, 0.0f },   // LEFT
  { PIN_RIGHT_TRIG, PIN_RIGHT_ECHO, true,  12.0f, 22.0f, 0.0f },   // RIGHT
  { PIN_REAR_TRIG,  PIN_REAR_ECHO,  (REAR_SENSOR_INSTALLED != 0), 15.0f, 0.0f, 3.0f }, // BACK
};

static const float FRONT_SLOW_CM          = 30.0f;  // start slowing down at this front distance

// Sensor filtering / validation
static const float   SENSOR_MIN_VALID_CM  = 2.0f;
static const float   SENSOR_MAX_VALID_CM  = 200.0f;
static const bool    ECHO_TIMEOUT_MEANS_OPEN = true; // no echo => treat as "very far" (200 cm)
static const uint32_t ULTRASONIC_TIMEOUT_US = 12000;  // ~2 m round trip
#define SAMPLE_WINDOW 5                               // median window per sensor
static const uint8_t MIN_VALID_SAMPLES    = 3;        // need >= this many valid samples in window
static const uint16_t SENSOR_INTERVAL_MS  = 30;       // pause between full sensor sweeps
static const uint16_t INTER_SENSOR_DELAY_MS = 5;      // pause between sensors (ultrasonic crosstalk)
static const uint16_t MOTOR_SETTLE_MS     = 150;      // wait after stopping before measuring/turning

// Motor / speed settings
static const float   BASE_SPEED_PCT       = 50.0f;
static const float   SLOW_SPEED_PCT       = 30.0f;
static const float   TURN_SPEED_PCT       = 45.0f;
static const int     PWM_MAX              = 255;
static const int     MOTOR_MIN_PWM        = 0;      // PWM needed to overcome stiction (calibrate)
static const bool    LEFT_MOTOR_REVERSED  = false;  // flip if the wheel runs backwards
static const bool    RIGHT_MOTOR_REVERSED = false;
static const float   LEFT_MOTOR_TRIM_PCT  = 0.0f;   // +/- percent to even out the two motors
static const float   RIGHT_MOTOR_TRIM_PCT = 0.0f;

// Calibration placeholders (MEASURE ON THE REAL ROBOT)
static const float   FULL_SPEED_CM_PER_S  = 40.0f;  // robot speed at 100% (open-loop estimate!)
static const uint16_t TURN_90_MS          = 450;    // V1 open-loop 90-degree pivot time at TURN_SPEED_PCT

// Wall centering (shared by both algorithms)
static const float   CENTER_TARGET_CM     = 10.0f;  // distance to keep from a single wall
static const float   CENTER_KP_PCT_PER_CM = 3.0f;
static const float   CENTER_MAX_PCT       = 15.0f;
static const float   CENTER_DEADBAND_CM   = 1.0f;

// Simulation geometry (only used in SIMULATION_MODE)
static const float   SIM_CELL_CM          = 20.0f;
