// maze_smart_config.h - tuning for VERSION 2 (maze_smart + heading + memory + matching).
// All values are EXAMPLES to be re-tuned on the real robot. Hardware pins/thresholds stay in sensor_config.h.
#pragma once
#include "sensor_config.h"

// ---- gyro / heading ----
static const uint16_t GYRO_CAL_SAMPLES     = 300;    // startup bias calibration (robot MUST be stationary)
static const float    GYRO_CAL_MAX_STD_DPS = 0.8f;   // reject calibration if noise is larger (robot moving?)
static const float    GYRO_DEADBAND_DPS    = 0.15f;  // ignore tiny rates after bias removal
static const float    GYRO_FILTER_ALPHA    = 0.5f;   // 1 = no filtering, smaller = smoother
static const float    GYRO_ZUPT_BLEND      = 0.5f;   // how strongly a stationary re-measurement updates the bias
static const float    HEADING_SNAP_TOL_DEG = 20.0f;  // snap to nearest 90 deg (orthogonal maze assumption) if this close
static const float    HEADING_CONF_TOL_DEG = 8.0f;   // snap error above this => heading "not confident"
static const float    DRIFT_WARN_DEG       = 25.0f;  // warn when one snap corrects more than this

// ---- closed-loop gyro turn ----
static const float    TURN_SLOWDOWN_DEG    = 25.0f;  // switch to fine speed this far from the target
static const float    TURN_FINE_SPEED_PCT  = 25.0f;
static const float    TURN_STOP_LEAD_DEG   = 1.0f;   // stop this early to allow for coasting
static const float    TURN_TOLERANCE_DEG   = 2.5f;   // acceptable final error
static const uint8_t  TURN_FINE_PASSES     = 2;
static const float    TURN_CLASS_90_TOL    = 15.0f;  // |rotation| within this of 90  => "90"
static const float    TURN_CLASS_180_TOL   = 25.0f;  // within this of 180 => "180"

// ---- corridor following / opening detection (TIME based, not distance!) ----
static const uint16_t OPENING_MIN_TIME_MS  = 450;    // a side opening must persist this long at BASE speed
                                                      // (re-tune if BASE_SPEED_PCT changes; it is NOT a distance)
// ---- fingerprints ----
static const float    FP_DIST_FREE_CM      = 6.0f;   // wall-distance differences below this are ignored (stop position varies)
static const float    FP_DIST_TOL_CM       = 14.0f;  // differences >= this score 0 for that wall
static const float    FP_W_PATTERN         = 0.60f;  // weight of the blocked/open pattern
static const float    FP_W_DIST            = 0.40f;  // weight of the wall distances
static const float    FP_UNKNOWN_PENALTY   = 0.05f;  // per slot that could not be compared
static const float    FP_ROT_PENALTY_UNSURE= 0.25f;  // rotated matches are only allowed when the heading is NOT trusted; they cost this much
static const float    FP_POSSIBLE_THRESH   = 0.60f;  // >= : "possible match" (never merged on this alone)
static const float    FP_MATCH_THRESH      = 0.85f;  // >= : strong match
static const float    FP_AMBIG_MARGIN      = 0.08f;  // best must beat the runner-up by this to be "unique"
static const uint8_t  FP_MIN_COMPARABLE    = 3;      // slots that must be comparable

// ---- maze memory / loops ----
#define MAX_NODES 24                                  // RAM: ~36 bytes per node (864 bytes for 24 nodes)
static const bool     CONFIRM_ON_SINGLE_STRONG_MATCH = false;  // false (safe): a place is only identified as an old one via a known edge
                                                               // or after CONFIRM_STEPS consistent nodes. true: trust one strong unique match
static const uint8_t  CONFIRM_STEPS        = 2;       // consecutive consistent nodes needed to confirm a "possible" match
static const float    SELF_LOOP_MIN_ROT_DEG= 270.0f;  // an edge returning to its own start node must wind around >= this
static const uint8_t  NO_DISCOVERY_LIMIT   = 14;      // node arrivals without anything new => loop recovery
static const uint8_t  VISIT_LIMIT          = 12;      // one node visited this often => loop recovery
#define ROUTE_HISTORY_LEN 32
static const uint8_t  ROUTE_REPEAT_LEN     = 3;       // identical route-step sequence this long, seen twice => loop
