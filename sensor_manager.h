// sensor_manager.h - ultrasonic reading, validation, median filtering, wall/open classification.
// Shared by V1 and V2 (neither algorithm owns a driver).
#pragma once
#include "sensor_config.h"

struct WallView {
  WallState state[DIR_COUNT];   // WS_WALL (blocked) / WS_OPEN (clear/opening) / WS_UNKNOWN
  float     dist[DIR_COUNT];    // filtered cm (valid only if distValid)
  bool      distValid[DIR_COUNT];
};

void sensorsInit();
void sensorsFlush();                  // forget old samples/states (call after turning)
void sensorsReadAll();                // take ONE new sample from each installed sensor, then classify
void sensorsFillWindow();             // SAMPLE_WINDOW fresh sweeps (robot should be stopped)
const WallView& sensorsView();
bool sensorsConfigOk(const char** why);   // sanity check of thresholds
float wallCenteringCorrectionPct(const WallView& v);  // + = steer right, - = steer left
