// display.h - 4-pin I2C OLED status screen (1.3" 128x64 SH1106, U8g2), V2 only.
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

// Hardware: 1.3" 128x64 OLED, SH1106 controller, I2C 0x3C, driven by the U8g2 library
// (U8G2_SH1106_128X64_NONAME_F_HW_I2C). Install "U8g2" in the Arduino Library Manager.
#ifndef DISPLAY_HEIGHT
#define DISPLAY_HEIGHT 64            // 128x64 panel (the PC layout test uses the same height)
#endif
#ifndef DISPLAY_I2C_ADDRESS
#define DISPLAY_I2C_ADDRESS 0x3C
#endif

void displayInit();                  // hardware: starts the OLED and checks MPU / APDS presence
void displayService();               // call often: redraws the page when it changes (throttled)
void displayPushLog(const char* text); // one log line for the LOG page (called from data_log)
