// display.h - 4-pin I2C OLED status screen (SSD1306 128x32 by default), V2 only.
// Pages cycle every few seconds:
//   1. SONAR   front / left / right distance and wall state
//   2. IMU     MPU presence + WHO_AM_I, heading, gyro bias, confidence
//   3. APDS    APDS-9960 presence + ID register
//   4. NAV     algorithm, state, map size, outcome
//   5. LOG     newest log lines (the same text the flash log records)
// Drawing into the frame buffer works in every build (so the PC tests can check layout);
// the I2C push is compiled out in SIMULATION_MODE.
#pragma once
#include "sensor_config.h"

#ifndef DISPLAY_HEIGHT
#define DISPLAY_HEIGHT 32            // 32 for 0.91" 128x32 modules, 64 for 128x64
#endif
#ifndef DISPLAY_I2C_ADDRESS
#define DISPLAY_I2C_ADDRESS 0x3C     // some modules use 0x3D
#endif
#ifndef DISPLAY_SH1106
#define DISPLAY_SH1106 0             // 1 = SH1106 controller (1.3" modules), 0 = SSD1306
#endif

void displayInit();                  // hardware: starts the OLED and checks MPU / APDS presence
void displayService();               // call often: redraws the page when it changes (throttled)
void displayPushLog(const char* text); // one log line for the LOG page (called from data_log)
