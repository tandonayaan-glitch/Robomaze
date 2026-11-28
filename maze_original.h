// maze_original.h - VERSION 1 (ORIGINAL) navigation. Frozen: do not change its rules.
// Greedy reactive algorithm: turn into any valid side opening (right preferred), dead end => 180.
// Uses only ultrasonic sensors + open-loop timed turns. No memory of the maze.
#pragma once
#include "sensor_config.h"

void        origInit();
void        origStep();           // call repeatedly from loop()
void        origHalt();           // stop motors, go to STOPPED (used by the selector when switching)
bool        origFinished();       // true in STOPPED / ERROR
const char* origStateName();
const char* origOutcome();        // "RUNNING", "STOPPED", or the error text
