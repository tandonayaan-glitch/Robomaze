// maze_memory.h - V2 maze graph: nodes = intersections / dead ends, edges = passages between them.
//
// World frame: quadrant 0..3 = start heading, +90, +180, +270 (clockwise). No physical coordinates are claimed.
// Fingerprints are stored in the ROBOT frame (front/left/right/back + heading) and converted to the world frame
// on demand, so the same intersection approached from another direction compares correctly.
#pragma once
#include "sensor_config.h"
#include "maze_smart_config.h"

enum ExitStatus : uint8_t { EX_UNKNOWN = 0, EX_BLOCKED, EX_UNEXPLORED, EX_EXPLORED };
static const int8_t TO_NONE = -1, TO_PENDING = -2;
enum FpFlags : uint8_t { FPF_BACK_INFERRED = 1, FPF_HEADING_UNSURE = 2 };
enum NodeType : uint8_t { NT_START = 0, NT_JUNCTION = 1, NT_DEAD_END = 2, NT_CORNER = 3 };

struct Fingerprint {
  uint8_t  dist[DIR_COUNT];     // cm, robot frame F,L,R,B (255 = no valid reading)
  uint8_t  st[DIR_COUNT];       // WallState per direction (WS_UNKNOWN / WS_WALL / WS_OPEN)
  uint8_t  hq;                  // heading quadrant when captured
  uint8_t  prevQ;               // previous movement direction (quadrant), 255 = none
  int16_t  headingDeci;         // heading in 0.1 degree
  uint8_t  flags;
};
struct ExitInfo { uint8_t status; int8_t to; uint8_t corners; int8_t netQ; };   // netQ: net turn along the edge in quarter turns (+ = clockwise)
struct Node {
  Fingerprint fp;
  ExitInfo ex[4];               // indexed by WORLD quadrant
  uint8_t visits, type, chain;
  int8_t  alias;                // >=0: merged into that node
  int8_t  hyp;                  // possible-match hypothesis: "I might be this node" (-1 none)
  int8_t  hypPrev;              // previous node in the hypothesis chain
};

void  memReset();
uint8_t memCount();                       // allocated slots (including merged-away ones)
uint8_t memRootCount();                   // distinct nodes after merging
Node& memNode(int8_t id);
int8_t memFind(int8_t id);                // follow alias links
int8_t memNewNode(const Fingerprint& fp, NodeType t);   // -1 when full
void  fpToWorld(const Fingerprint& fp, uint8_t ws[4], uint8_t wd[4]);
uint8_t relToWorld(uint8_t hq, Dir rel);  // quadrant a robot-relative direction points to
void  memInitExits(Node& n);              // exits from the fingerprint (back slot left for the caller)
bool  memReconcile(int8_t id, const Fingerprint& obs);  // false = new observation contradicts stored exits
bool  memMerge(int8_t a, int8_t b);       // alias a -> b ; false (and no change) if contradictory
bool  memMergeMany(const int8_t* a, const int8_t* b, uint8_t n);   // atomic: merge a[i] -> b[i] for all i, or none
int8_t memFirstHopToUnexplored(int8_t from, int8_t* target);   // quadrant of first exit toward nearest unexplored; -1 none
uint8_t memUnexploredCount(int8_t id);
void  memDump();
