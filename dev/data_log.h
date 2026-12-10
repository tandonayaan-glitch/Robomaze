// data_log.h - persistent text log of everything the robot does.
//   ESP32 (Arduino core):  one text file on the on-board LittleFS flash, /robot_log.txt
//   PC build (HOST_BUILD): robot_log.txt in the current folder (for testing the logger itself)
//   other boards:          logging is off (no file system assumed)
//
// Each line:  <millis> <TAG> <text>
// Read it back over USB: send 'l' on the Serial Monitor (the robot must be stopped: send 'x' first).
// Erase it:              send 'K' (also only when stopped).
#pragma once
#include "sensor_config.h"

// Log every Nth gyro sample (1 = every sample). Gyro lines are the biggest stream. Measured on the
// PC simulator: ~2.6 KB per second of run at N=10, so a ~1.3 MB data partition holds about 8 minutes.
// N=1 fills it in about a minute. See README "Data log" for partition sizes.
#ifndef LOG_GYRO_EVERY_N
#define LOG_GYRO_EVERY_N 10
#endif
#ifndef NAV_ALGORITHM          // V1.ino has no selector and so no define; V1 is algorithm 1
#define NAV_ALGORITHM 1
#endif

void logInit();                                          // called from platformInit()
void logSetLineHook(void (*fn)(const char*));           // every line is also passed here (V2: the OLED)
bool logEnabled();
void logLine(const char* tag, const char* fmt, ...);     // one line: "<ms> <TAG> <formatted text>"
void logFlush();                                         // push buffered bytes to flash
void logDumpToSerial();                                  // prints the whole file between markers
void logErase();                                         // deletes the file and starts a new one
uint32_t logBytesWritten();                              // bytes written since boot (this run)
