// Unit tests for fingerprint matching, rotation handling, topology rules, merging and route history.
// Build/run:  ./build.sh && ./test_matching
#include <Arduino.h>
#include "../maze_memory.h"
#include "../loop_detection.h"

SerialShim Serial;
unsigned long millis() { return 0; }
unsigned long micros() { return 0; }

static int failures = 0, checks = 0;
#define CHECK(cond, msg) do { checks++; if (!(cond)) { failures++; printf("FAIL: %s  (line %d)\n", msg, __LINE__); } else printf("ok:   %s\n", msg); } while (0)

// helper: robot-frame fingerprint. d* in cm, 255 = unknown. Wall if <= 12 (front <= 15), open otherwise.
static Fingerprint mk(uint8_t hq, int front, int left, int right, bool backOpen = true) {
  Fingerprint f; memset(&f, 0, sizeof f);
  int d[3] = { front, left, right };
  for (int i = 0; i < 3; i++) { f.dist[i] = d[i]; f.st[i] = d[i] <= (i == 0 ? 15 : 17) ? WS_WALL : WS_OPEN; }
  f.st[DIR_BACK] = backOpen ? WS_OPEN : WS_UNKNOWN; f.dist[DIR_BACK] = 255; f.hq = hq; f.prevQ = 255;
  return f;
}

int main() {
  printf("--- 1. spec example: same intersection, slightly different readings ---\n");
  Fingerprint a = mk(0, 12, 45, 11), b = mk(0, 13, 43, 12);
  MatchResult r = fpCompare(a, b, true);
  CHECK(r.score >= FP_MATCH_THRESH && r.rot == 0, "12/45/11 vs 13/43/12 cm is a strong match");

  printf("--- 2. same physical T-junction approached from another direction ---\n");
  // Junction exits (world): N blocked(wall 10 cm away), E open, S open, W open.
  Fingerprint fromStem  = mk(0, 13, 69, 71);     // heading N, wall ahead, E=right, W=left open, S=back
  Fingerprint fromWest  = mk(1, 90, 10, 100);    // heading E: front open, left(N) wall, right(S) open, back(W) open
  Fingerprint fromEast  = mk(3, 85, 100, 10);    // heading W: front open, left(S) open, right(N) wall
  CHECK(fpCompare(fromStem, fromWest, true).score >= FP_MATCH_THRESH && fpCompare(fromStem, fromWest, true).rot == 0, "stem approach vs west approach: strong match in the world frame");
  CHECK(fpCompare(fromWest, fromEast, true).score >= FP_MATCH_THRESH, "west approach vs east approach: strong match");

  printf("--- 3. rotation: same place seen with a heading that is off by one quarter turn ---\n");
  Fingerprint rotated = fromStem; rotated.hq = 1;           // heading estimate wrong by 90 deg
  MatchResult rt = fpCompare(fromStem, rotated, true);
  CHECK(rt.score < FP_POSSIBLE_THRESH, "trusted heading: a rotated match is rejected");
  MatchResult ru = fpCompare(fromStem, rotated, false);
  CHECK(ru.score >= FP_POSSIBLE_THRESH && ru.rot != 0 && ru.score < FP_MATCH_THRESH, "untrusted heading: rotation search finds it, but only as a POSSIBLE match");

  printf("--- 4. different intersections must not match ---\n");
  Fingerprint cross = mk(0, 70, 70, 70);
  CHECK(fpCompare(fromStem, cross, true).score == 0.0f, "T-junction vs 4-way: pattern mismatch -> 0");
  Fingerprint dead = mk(0, 13, 10, 10);
  CHECK(fpCompare(fromStem, dead, true).score == 0.0f, "T-junction vs dead end: 0");
  Fingerprint wide = mk(0, 45, 69, 71);                    // same pattern?  front is OPEN here (45 cm) -> different
  CHECK(fpCompare(fromStem, wide, true).score == 0.0f, "front wall vs front open: 0");
  Fingerprint wideT = mk(0, 13, 69, 71); wideT.dist[DIR_FRONT] = 40; wideT.st[DIR_FRONT] = WS_WALL;   // same pattern, wall 40 cm away
  MatchResult rw = fpCompare(fromStem, wideT, true);
  CHECK(rw.score < FP_MATCH_THRESH && rw.score >= FP_POSSIBLE_THRESH, "same pattern but very different wall distance: only POSSIBLE, never strong");
  Fingerprint partial = mk(0, 13, 69, 71, false);          // back unknown: fewer comparable slots, small penalty
  CHECK(fpCompare(fromStem, partial, true).score >= FP_POSSIBLE_THRESH, "an unmeasured slot lowers but does not destroy a match");

  printf("--- 5. identifyNode: topology + uniqueness ---\n");
  memReset();
  int8_t n0 = memNewNode(mk(0, 10, 10, 10, false), NT_START);               // start (dead end), exits: N wall...
  int8_t n1 = memNewNode(fromStem, NT_JUNCTION);                            // T junction
  int8_t n2 = memNewNode(fromStem, NT_JUNCTION);                            // an identical-looking T somewhere else
  memNode(n0).ex[2].status = EX_EXPLORED; memNode(n0).ex[2].to = n1;        // start -> n1
  memNode(n1).ex[2].status = EX_EXPLORED; memNode(n1).ex[2].to = n0;        // n1's south exit goes back to start
  // arrive at a new T coming from n2's east exit, heading E (hq 1): its back exit is W (3)
  Fingerprint obs = mk(1, 90, 10, 100);
  IdentifyResult ir = identifyNode(obs, n0, true, 0);       // arriving from the start node's east exit
  CHECK(ir.candidates == 2, "both identical T-junctions are topologically possible candidates");
  // n1 and n2 are identical and both topologically possible -> must NOT be called STRONG (not unique)
  CHECK(ir.cls != MATCH_STRONG, "two identical possible candidates -> not a strong match (ambiguous)");
  // make n2 impossible: its west (back) exit is already used by an edge to a DIFFERENT node than where we came from
  memNode(n2).ex[3].status = EX_EXPLORED; memNode(n2).ex[3].to = n1;
  memNode(n1).ex[3].status = EX_UNEXPLORED;
  ir = identifyNode(obs, n0, true, 0);
  CHECK(ir.node == n1 && ir.cls == MATCH_STRONG, "unique topologically-possible candidate -> strong");
  memNode(n1).ex[3].status = EX_EXPLORED; memNode(n1).ex[3].to = n2;       // n1's west exit leads somewhere else
  ir = identifyNode(obs, n0, true, 0);
  CHECK(ir.node != n1, "candidate whose back exit already leads to a different node is rejected");
  ir = identifyNode(obs, n0, false, 0);
  CHECK(ir.cls != MATCH_STRONG, "untrusted heading never gives a strong match");
  CHECK(!arrivalTopologyOk(n2, n2, 3, 90.0f), "a node cannot be its own neighbour through a straight edge");
  CHECK(arrivalTopologyOk(n2, n2, 3, 360.0f) == (memNode(n2).ex[3].status != EX_EXPLORED || memFind(memNode(n2).ex[3].to) == n2), "...unless the edge winds around (360 deg)");

  printf("--- 6. merging ---\n");
  memReset();
  int8_t a0 = memNewNode(fromStem, NT_JUNCTION), a1 = memNewNode(fromStem, NT_JUNCTION);
  CHECK(memMerge(a1, a0) && memFind(a1) == a0 && memRootCount() == 1, "compatible nodes merge");
  memReset();
  int8_t t = memNewNode(fromStem, NT_JUNCTION), c = memNewNode(cross, NT_JUNCTION);
  CHECK(!memMerge(t, c) && memFind(t) == t && memRootCount() == 2, "contradicting exits (wall vs open): merge refused, nothing changed");

  printf("--- 7. route history ---\n");
  memReset();
  int8_t h0 = memNewNode(fromStem, NT_JUNCTION), h1 = memNewNode(cross, NT_JUNCTION), h2 = memNewNode(dead, NT_DEAD_END), h3 = memNewNode(wideT, NT_JUNCTION);
  loopHistoryReset();
  loopHistoryAdd(h0, 1, h1); loopHistoryAdd(h1, 2, h2); loopHistoryAdd(h2, 0, h3);
  CHECK(!loopHistoryRepeated(), "no repeat yet");
  loopHistoryAdd(h0, 1, h1); loopHistoryAdd(h1, 2, h2); loopHistoryAdd(h2, 0, h3);
  CHECK(loopHistoryRepeated(), "same 3-step route twice -> loop suspected");

  printf("\n%d checks, %d failed\n", checks, failures);
  return failures ? 1 : 0;
}
