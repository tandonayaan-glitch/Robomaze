// nav_selector.h - the ONLY place that chooses between the two navigation algorithms.
// Exactly one algorithm is active at a time; the other is halted and never touches the motors.
#pragma once
#include "sensor_config.h"

void        navInit(uint8_t algo);        // 1 = ORIGINAL, 2 = SMART
void        navStep();
bool        navFinished();
uint8_t     navActive();
const char* navStateName();
const char* navOutcome();
bool        navSwitch(uint8_t algo);      // only allowed while the active algorithm is stopped / finished
