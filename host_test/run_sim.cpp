// Host test runner: runs the real navigation code against the simulated maze on a PC.
// build: see host_test/build.sh      usage: ./run_sim --maze N --algo 1|2 [options]
#include <Arduino.h>
#include <string>
#include <vector>
#include "../sensor_config.h"
#include "../platform.h"
#include "../motor_control.h"
#include "../sensor_manager.h"
#include "../sim_world.h"
#include "../nav_selector.h"
#include "../maze_smart.h"
#include "../maze_memory.h"

SerialShim Serial;
unsigned long millis() { return nowMs(); }
unsigned long micros() { return nowUs(); }

// ---- ground-truth bookkeeping (TEST ONLY: the algorithm never sees the simulator's true position) ----
static int truthX[MAX_NODES], truthY[MAX_NODES];
static int falseMatches = 0, events = 0;
static bool trace = false;
static void onEvent(uint8_t ev, int8_t a, int8_t b) {
  int cx, cy; simTruthCell(cx, cy); events++;
  if (trace) printf("  [truth] event=%d a=%d b=%d at cell (%d,%d)\n", ev, a, b, cx, cy);
  if (ev == SEV_NODE_NEW || ev == SEV_START) { truthX[a] = cx; truthY[a] = cy; }
  else if (ev == SEV_NODE_KNOWN_EDGE || ev == SEV_LOOP_CLOSURE) { if (truthX[a] != cx || truthY[a] != cy) { falseMatches++; printf("FALSE MATCH: node %d is cell (%d,%d) but robot is at (%d,%d)\n", a, truthX[a], truthY[a], cx, cy); } }
  else if (ev == SEV_MERGED) { if (truthX[a] != truthX[b] || truthY[a] != truthY[b]) { falseMatches++; printf("FALSE MERGE: node %d (%d,%d) with node %d (%d,%d)\n", a, truthX[a], truthY[a], b, truthX[b], truthY[b]); } }
}
static int expectedNodes() {
  int w, h; simMazeInfo(w, h); int n = 0, sx = 0, sy = 0; simTruthCell(sx, sy);
  for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
    if (!simCellOpen(x, y)) continue;
    int o = simCellOpen(x+1,y) + simCellOpen(x-1,y) + simCellOpen(x,y+1) + simCellOpen(x,y-1);
    bool straight = (simCellOpen(x+1,y) && simCellOpen(x-1,y)) || (simCellOpen(x,y+1) && simCellOpen(x,y-1));
    if (o != 2 || !straight) n++;     // junctions, dead ends and corners are nodes
  }
  return n;
}

int main(int argc, char** argv) {
  int maze = 0, algo = 1; bool verbose = false, explore = false; uint32_t seed = 12345; uint32_t capMs = 900000;
  SimParams& sp = simParams();
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    auto next = [&]() { return i + 1 < argc ? argv[++i] : (char*)"0"; };
    if (a == "--maze") maze = atoi(next()); else if (a == "--algo") algo = atoi(next());
    else if (a == "--verbose") verbose = true; else if (a == "--trace") trace = true; else if (a == "--explore") explore = true;
    else if (a == "--seed") seed = (uint32_t)atol(next()); else if (a == "--cap-ms") capMs = (uint32_t)atol(next());
    else if (a == "--no-noise") { sp.noiseCm = 0; sp.dropoutProb = 0; sp.spikeProb = 0; sp.gyroNoiseDps = 0; }
    else if (a == "--turn-err") sp.turnRateErrPct = atof(next());
    else if (a == "--gyro-bias") sp.gyroBiasDps = atof(next());
    else if (a == "--list") { for (int m = 0; m < simMazeCount(); m++) printf("%d %s %s\n", m, simMazeName(m), simMazeHasGoal(m) ? "goal" : "explore-only"); return 0; }
  }
  Serial.enabled = verbose;
  platformInit(); platformSeed(seed);
  simInit(maze, seed);
  if (algo == 2) smartSetHook(onEvent);
  int startX, startY; simTruthCell(startX, startY);
  int expected = expectedNodes();
  { // the start cell is always a node; count it once even if it is a corridor cell
    int o = simCellOpen(startX+1,startY) + simCellOpen(startX-1,startY) + simCellOpen(startX,startY+1) + simCellOpen(startX,startY-1);
    bool st = (simCellOpen(startX+1,startY) && simCellOpen(startX-1,startY)) || (simCellOpen(startX,startY+1) && simCellOpen(startX,startY-1));
    if (o == 2 && st) expected++;
  }
  navInit(algo);
  bool goalMode = simMazeHasGoal(maze) && !explore;
  const char* outcome = "TIMEOUT"; uint32_t lastTr = 0;
  while (nowMs() < capMs) {
    navStep();
    if (trace && nowMs() / 500 != lastTr) { lastTr = nowMs() / 500; float px, py, pyaw; simPose(px, py, pyaw); printf("  [pose] t=%lu x=%.1f y=%.1f yaw=%.1f coll=%u L=%.0f R=%.0f\n", (unsigned long)nowMs(), px, py, pyaw, simCollisions(), motorCmdLeft(), motorCmdRight()); }
    if (goalMode && simGoalReached()) { outcome = "GOAL"; break; }
    if (navFinished()) { outcome = navOutcome(); break; }
  }
  printf("RESULT maze=%s algo=%d outcome=\"%s\" t_s=%.1f travel_cm=%.0f collisions=%u",
         simMazeName(maze), algo, outcome, nowMs() / 1000.0, simTravelCm(), simCollisions());
  if (algo == 2) {
    int roots = memRootCount(), dup = 0;
    for (int i = 0; i < memCount(); i++) { if (memNode(i).alias >= 0) continue; for (int j = i + 1; j < memCount(); j++) if (memNode(j).alias < 0 && truthX[i] == truthX[j] && truthY[i] == truthY[j]) dup++; }
    const SmartStats& ss = smartStats();
    printf(" nodes=%d expected=%d dupNodes=%d falseMatches=%d closures=%u possible=%u merges=%u backtracks=%u recoveries=%u inconsist=%u",
           roots, expected, dup, falseMatches, ss.loopClosures, ss.possibleMatches, ss.merges, ss.backtracks, ss.recoveries, ss.inconsistencies);
  }
  printf("\n");
  return 0;
}
