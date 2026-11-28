// maze_smart.h - VERSION 2 (SMART) navigation: MPU heading + ultrasonic fingerprints + maze graph.
// Completely independent of maze_original.*; shares only the hardware layer (sensors, motors, platform).
#pragma once
#include "sensor_config.h"

void        smartInit();
void        smartStep();
void        smartHalt();
bool        smartFinished();
const char* smartStateName();
const char* smartOutcome();      // "RUNNING", "EXPLORATION COMPLETE", "STOPPED", or an error text

// ---- optional observer (used by the host tests to compare decisions against simulator ground truth) ----
enum SmartEvent : uint8_t { SEV_START = 1, SEV_NODE_NEW, SEV_NODE_KNOWN_EDGE, SEV_LOOP_CLOSURE, SEV_POSSIBLE_MATCH, SEV_MERGED };
typedef void (*SmartHook)(uint8_t event, int8_t nodeA, int8_t nodeB);
void smartSetHook(SmartHook h);

struct SmartStats {
  uint16_t arrivals, newNodes, knownEdgeArrivals, loopClosures, possibleMatches, merges, backtracks, corners, uturns,
           inconsistencies, recoveries, loopsSuspected;
};
const SmartStats& smartStats();
