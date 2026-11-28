// loop_detection.h - fingerprint similarity (rotation aware), arrival identification, route-history loop check (V2)
#pragma once
#include "maze_memory.h"

struct MatchResult { float score; uint8_t rot; float second; };   // rot: rotation of b relative to a (0 = same world frame)
MatchResult fpCompare(const Fingerprint& stored, const Fingerprint& observed, bool headingConfident);

// STRONG = high score, unique among topologically possible nodes, heading trusted, no frame rotation.
// Even a STRONG match is only evidence, never proof (unseen look-alike places may exist) - see maze_smart.cpp.
enum MatchClass : uint8_t { MATCH_NONE = 0, MATCH_POSSIBLE = 1, MATCH_STRONG = 2 };
struct IdentifyResult { MatchClass cls; int8_t node; float score; uint8_t rot; float second; uint8_t candidates; };

// May the node `cand` be the place we just arrived at, coming from `prev` (leaving through its exit) and
// entering `cand` through world quadrant `backQ` (the side we came from)?  Pure topology rule.
bool arrivalTopologyOk(int8_t cand, int8_t prev, uint8_t backQ, float netRotDeg);

// Compare an observation with every stored node and classify the best candidate.
IdentifyResult identifyNode(const Fingerprint& obs, int8_t prev, bool headingConfident, float netRotDeg);

// Route history ("sequence of intersections"), independent of turn counting
void loopHistoryReset();
void loopHistoryAdd(int8_t from, uint8_t exitQ, int8_t to);
bool loopHistoryRepeated();     // the last ROUTE_REPEAT_LEN steps already occurred earlier as a block
