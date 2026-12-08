// =============================================================================
//  maze_smart.cpp - VERSION 2 (SMART maze solver)
//
//  Idea: treat the maze as a graph. Straight corridors are edges; junctions, corners and dead ends are nodes.
//  At every node the robot stops, takes a multi-sample ultrasonic fingerprint, stores the gyro heading,
//  and asks "have I been here before?" (rotation-aware fingerprint match + graph consistency).
//  It then explores UNEXPLORED exits first (right-hand preference) and, when a node is finished,
//  backtracks along explored edges to the nearest node that still has an unexplored exit.
//
//  Honest limits: no wheel encoders => no distances, no metric coordinates. Corridors are assumed to meet
//  at ~90 degrees (heading is snapped to multiples of 90). Location recognition is topological and can be
//  wrong in perfectly periodic mazes; uncertain matches are kept as "possible" and only merged after
//  CONFIRM_STEPS consecutive consistent nodes, or when loop recovery has to force a decision.
// =============================================================================
#include "maze_smart.h"
#include "sensor_manager.h"
#include "motor_control.h"
#include "platform.h"
#include "heading_tracker.h"
#include "imu_mpu.h"
#include "maze_memory.h"
#include "loop_detection.h"
#include "maze_smart_config.h"
#include "data_log.h"

enum SmState : uint8_t { SM_INITIALISING, SM_FOLLOWING, SM_ARRIVED, SM_TURNING, SM_BACKTRACKING, SM_RECOVERY,
                         SM_COMPLETE, SM_ERROR, SM_STOPPED };
struct SideTrk { bool armed, active, confirmed; uint32_t startMs; };

static SmState st = SM_INITIALISING;
static SideTrk trk[2];                         // 0 = left, 1 = right
static int8_t  curNode = -1, departNode = -1;
static uint8_t departQ = 0, edgeCorners = 0;
static float   departHeading = 0;
static uint32_t edgeMoveMs = 0, lastTickMs = 0;
static uint16_t noDiscovery = 0;
static bool    backtracking = false, estopHandled = false;
static uint8_t frontInvalidTicks = 0;
static const char* outcome = "RUNNING";
static SmartStats stats;
static SmartHook hook = 0;
static const bool PREFER_LEFT = (NAV_PREFER_LEFT != 0);

void smartSetHook(SmartHook h) { hook = h; }
const SmartStats& smartStats() { return stats; }
bool smartFinished() { return st == SM_COMPLETE || st == SM_ERROR || st == SM_STOPPED; }
const char* smartOutcome() { return outcome; }
const char* smartStateName() {
  switch (st) {
    case SM_INITIALISING: return "INITIALISING"; case SM_FOLLOWING: return backtracking ? "BACKTRACKING" : "FOLLOWING";
    case SM_ARRIVED: return "ARRIVED_AT_NODE"; case SM_TURNING: return "TURNING"; case SM_BACKTRACKING: return "BACKTRACKING";
    case SM_RECOVERY: return "LOOP_RECOVERY"; case SM_COMPLETE: return "COMPLETE"; case SM_ERROR: return "ERROR"; default: return "STOPPED";
  }
}
static void emit(uint8_t ev, int8_t a, int8_t b) {
  logLine("EVENT", "sev=%d a=%d b=%d", (int)ev, (int)a, (int)b);     // every node / match / merge event
  if (hook) hook(ev, a, b);
}

static void enterError(const char* msg) {
  motorStop(); outcome = msg; st = SM_ERROR;
  Serial.print(F("ERROR: ")); Serial.println(msg);
  logLine("ERROR", "%s", msg);
}
static void setState(SmState s) { if (emergencyStopLatched() && s != SM_STOPPED && s != SM_INITIALISING) return; st = s; }

// ------------------------------------------------------------------ printing helpers
static void printWs(uint8_t s) { Serial.print(s == WS_WALL ? F("BLOCKED") : (s == WS_OPEN ? F("OPEN") : F("UNKNOWN"))); }
static void printFp(const Fingerprint& fp) {
  static const char* nm[4] = { "FRONT", "LEFT", "RIGHT", "BACK" };
  for (uint8_t d = 0; d < DIR_COUNT; d++) {
    Serial.print(nm[d]); Serial.print(F(": ")); printWs(fp.st[d]);
    if (fp.dist[d] != 255) { Serial.print(F(" (")); Serial.print((int)fp.dist[d]); Serial.print(F(" cm)")); }
    if (d == DIR_BACK && (fp.flags & FPF_BACK_INFERRED)) Serial.print(F(" [inferred: where we came from]"));
    Serial.println();
  }
  Serial.print(F("HEADING: ")); Serial.print(fp.headingDeci / 10.0f, 1); Serial.print(F(" deg  facing quadrant ")); Serial.println((int)fp.hq);
}

// ------------------------------------------------------------------ side-opening trackers (TIME based)
static void disarmOpenSides() {
  for (uint8_t i = 0; i < 2; i++) {
    trk[i].active = trk[i].confirmed = false;
    trk[i].armed = sensorsView().state[i == 0 ? DIR_LEFT : DIR_RIGHT] != WS_OPEN;   // the opening we stand in is not new
  }
}
static void updateTrackers(const WallView& v, uint32_t now) {
  for (uint8_t i = 0; i < 2; i++) {
    WallState s = v.state[i == 0 ? DIR_LEFT : DIR_RIGHT]; SideTrk& t = trk[i];
    if (s == WS_OPEN) {
      if (!t.armed) continue;
      if (!t.active) { t.active = true; t.startMs = now; }
      if (now - t.startMs >= OPENING_MIN_TIME_MS) t.confirmed = true;
    } else { t.active = t.confirmed = false; if (s == WS_WALL) t.armed = true; }
  }
}
static void resumeFollowing() {            // after any stop/turn: refill the sensor window, then drive on
  sensorsFlush(); sensorsFillWindow(); disarmOpenSides();
  frontInvalidTicks = 0; lastTickMs = nowMs(); setState(SM_FOLLOWING);
}

// ------------------------------------------------------------------ fingerprint capture
static Fingerprint buildFingerprint(const WallView& v) {
  Fingerprint fp; memset(&fp, 0, sizeof(fp));
  for (uint8_t d = 0; d < DIR_COUNT; d++) {
    fp.st[d] = v.state[d];
    fp.dist[d] = v.distValid[d] ? (uint8_t)(v.dist[d] > 254 ? 254 : v.dist[d]) : 255;
  }
  if (!SENSOR_CFG[DIR_BACK].installed) {                      // no rear sensor: the side we arrived from is open by construction
    if (departNode >= 0) { fp.st[DIR_BACK] = WS_OPEN; fp.dist[DIR_BACK] = 255; fp.flags |= FPF_BACK_INFERRED; }
    else fp.st[DIR_BACK] = WS_UNKNOWN;
  }
  fp.hq = headingQuadrant(); fp.prevQ = departNode >= 0 ? departQ : 255; fp.headingDeci = (int16_t)(headingDeg() * 10.0f);
  if (!headingConfident()) fp.flags |= FPF_HEADING_UNSURE;
  return fp;
}

// ------------------------------------------------------------------ turning
static bool doTurn(int8_t sign, float deg) {
  setState(SM_TURNING);
  TurnRecord rec;
  bool ok = headingTurn(sign, deg, rec);
  if (!ok) { if (emergencyStopLatched()) setState(SM_STOPPED); else enterError("gyro turn failed (timeout / not reached)"); return false; }
  headingSnap();
  return true;
}
static bool turnToQuadrant(uint8_t from, uint8_t to) {
  uint8_t delta = (to - from) & 3;
  if (delta == 0) return true;
  if (delta == 1) return doTurn(+1, 90);
  if (delta == 3) return doTurn(-1, 90);
  stats.uturns++; return doTurn(+1, 180);
}

// ------------------------------------------------------------------ exit selection
static int8_t chooseExit(int8_t id, uint8_t hq) {
  Node& n = memNode(id);
  Dir order[3] = { PREFER_LEFT ? DIR_LEFT : DIR_RIGHT, PREFER_LEFT ? DIR_RIGHT : DIR_LEFT, DIR_FRONT };
  int8_t hyp = n.hyp >= 0 ? memFind(n.hyp) : -1;
  // While this node MIGHT be a repeat of node `hyp`, first take an exit that `hyp` already explored: following it
  // either lands on the node the map predicts (hypothesis confirmed) or on something else (refuted) - cheap and decisive.
  if (hyp >= 0)
    for (uint8_t k = 0; k < 3; k++) {
      uint8_t q = relToWorld(hq, order[k]);
      if (n.ex[q].status == EX_UNEXPLORED && memNode(hyp).ex[q].status == EX_EXPLORED && memNode(hyp).ex[q].to >= 0) {
        Serial.println(F("TESTING possible match: following an exit the earlier node already explored")); backtracking = false; return (int8_t)q;
      }
    }
  for (uint8_t k = 0; k < 3; k++) {                           // otherwise: right-hand preference among unexplored exits
    uint8_t q = relToWorld(hq, order[k]);
    if (n.ex[q].status == EX_UNEXPLORED) { backtracking = false; return (int8_t)q; }
  }
  int8_t target = -1; int8_t q = memFirstHopToUnexplored(id, &target);
  if (q >= 0) { backtracking = true; stats.backtracks++; Serial.print(F("BACKTRACK toward node ")); Serial.println((int)target); return q; }
  return -1;
}

static void enterComplete() {
  motorStop(); outcome = "EXPLORATION COMPLETE"; st = SM_COMPLETE;
  Serial.println(F("EXPLORATION COMPLETE: no unexplored exits remain")); memDump();
}

// ------------------------------------------------------------------ loop recovery
static void loopRecovery(const __FlashStringHelper* why) {
  setState(SM_RECOVERY); motorStop(); stats.recoveries++;
  Serial.print(F("LOOP RECOVERY: ")); Serial.println(why);
  logLine("RECOVERY", "%s", (const char*)why);
  Serial.println(F("  1) stop  2) re-check stored fingerprints  3) check route history  4) force-resolve pending possible matches"));
  for (uint8_t i = 0; i < memCount(); i++) {
    Node& n = memNode(i);
    if (n.alias >= 0 || n.hyp < 0) continue;
    int8_t a = i, b = memFind(n.hyp);
    if (memMergeMany(&a, &b, 1)) { stats.merges++; Serial.print(F("  forced merge node ")); Serial.print((int)a); Serial.print(F(" -> ")); Serial.println((int)b); emit(SEV_MERGED, a, b); }
    else n.hyp = -1;                                               // contradiction: it really is a different place
  }
  noDiscovery = 0; loopHistoryReset();
  if (departNode >= 0) departNode = memFind(departNode);
  if (curNode >= 0) curNode = memFind(curNode);
}

// ------------------------------------------------------------------ the heart: identify node, update graph, choose exit
static void processNode(const WallView& v) {
  stats.arrivals++;
  bool hc = headingConfident();
  Fingerprint fp = buildFingerprint(v);
  int8_t dep = departNode >= 0 ? memFind(departNode) : -1;
  float netRot = dep >= 0 ? headingDeg() - departHeading : 0;
  uint8_t hq = fp.hq, backQ = (hq + 2) & 3;
  int8_t netQ = (int8_t)floorf(netRot / 90.0f + (netRot < 0 ? -0.5f : 0.5f));
  bool dead = fp.st[DIR_FRONT] == WS_WALL && fp.st[DIR_LEFT] == WS_WALL && fp.st[DIR_RIGHT] == WS_WALL;
  bool corner = fp.st[DIR_FRONT] == WS_WALL && ((fp.st[DIR_LEFT] == WS_OPEN) != (fp.st[DIR_RIGHT] == WS_OPEN));
  // Corners are nodes too (degree 2). That lets the robot recognise the START cell and corners of a pure ring
  // when it comes back to them, instead of treating a passage through them as part of an edge.
  NodeType type = dep < 0 ? NT_START : (dead ? NT_DEAD_END : (corner ? NT_CORNER : NT_JUNCTION));
  if (corner) stats.corners++;
  int8_t id = -1; bool discovered = false, link = (dep >= 0);
  int8_t hypFor = -1, chainY = -1; uint8_t chainLen = 0;

  Serial.println(F("=== NODE ANALYSIS ===")); printFp(fp);
  Serial.print(F("EDGE: corners=")); Serial.print((int)edgeCorners); Serial.print(F(" net rotation=")); Serial.print(netRot, 0);
  Serial.print(F(" deg, moving time=")); Serial.print((unsigned long)edgeMoveMs); Serial.println(F(" ms (time only - not a distance)"));

  if (dep < 0) {
    id = memNewNode(fp, type); stats.newNodes++; discovered = true; Serial.println(F("MATCH: start node")); emit(SEV_START, id, -1);
  } else {
    ExitInfo de = memNode(dep).ex[departQ];
    if (de.status == EX_EXPLORED && de.to >= 0) {                         // re-traversing a known edge: expected node is known
      int8_t X = memFind(de.to); MatchResult r = fpCompare(memNode(X).fp, fp, hc);
      if (r.score >= FP_POSSIBLE_THRESH) {
        id = X; stats.knownEdgeArrivals++; Serial.print(F("MATCH: known edge to node ")); Serial.print((int)X); Serial.print(F(" score ")); Serial.println(r.score, 2);
        if (de.corners != edgeCorners || de.netQ != netQ) { Serial.println(F("  note: edge signature (corners / net turn) differs from the stored edge")); stats.inconsistencies++; }
        emit(SEV_NODE_KNOWN_EDGE, X, -1);
      } else {
        Serial.print(F("MAP INCONSISTENCY: expected node ")); Serial.print((int)X); Serial.print(F(" but fingerprint score is only ")); Serial.println(r.score, 2);
        stats.inconsistencies++; link = false; id = memNewNode(fp, type); stats.newNodes++; discovered = true; emit(SEV_NODE_NEW, id, -1);
      }
    } else {
      // (a) can a previous "possible match" hypothesis be tested against what the graph predicts for this edge?
      int8_t pd = memNode(dep).hyp;
      if (pd >= 0) {
        int8_t X = memFind(pd); const ExitInfo& xe = memNode(X).ex[departQ];
        if (xe.status == EX_EXPLORED && xe.to >= 0) {
          int8_t Y = memFind(xe.to); MatchResult r = fpCompare(memNode(Y).fp, fp, hc);
          const ExitInfo& yb = memNode(Y).ex[backQ];
          bool sig = (xe.corners == edgeCorners && xe.netQ == netQ);     // the passage itself must look the same too
          if (r.score >= FP_POSSIBLE_THRESH && sig && yb.status == EX_EXPLORED && memFind(yb.to) == X) { chainY = Y; chainLen = memNode(dep).chain + 1; }
          else { Serial.println(F("HYPOTHESIS REFUTED: next node does not match what the earlier match predicts")); memNode(dep).hyp = -1; }
        } else if (xe.status == EX_BLOCKED) { Serial.println(F("HYPOTHESIS REFUTED: predicted exit is blocked")); memNode(dep).hyp = -1; }
      }
      // (b) compare with all stored nodes
      IdentifyResult ir = identifyNode(fp, dep, hc, netRot);
      Serial.print(F("MATCH: candidates=")); Serial.print((int)ir.candidates);
      if (ir.node >= 0) { Serial.print(F(" best=node ")); Serial.print((int)ir.node); Serial.print(F(" score ")); Serial.print(ir.score, 2);
        Serial.print(F(" runner-up ")); Serial.print(ir.second, 2); Serial.print(F(" rot ")); Serial.print((int)ir.rot); }
      Serial.println();
      if (ir.cls == MATCH_STRONG && CONFIRM_ON_SINGLE_STRONG_MATCH) {
        id = ir.node; stats.loopClosures++; Serial.print(F("LOOP CLOSURE: confirmed - this is node ")); Serial.println((int)id); emit(SEV_LOOP_CLOSURE, id, -1);
      } else {
        id = memNewNode(fp, type); stats.newNodes++; discovered = true;
        if (id >= 0) emit(SEV_NODE_NEW, id, -1);
        if (id >= 0 && chainY >= 0) { hypFor = chainY; }
        else if (id >= 0 && ir.cls != MATCH_NONE) { hypFor = ir.node; chainLen = 1; stats.possibleMatches++; emit(SEV_POSSIBLE_MATCH, id, ir.node);
          Serial.print(F("POSSIBLE MATCH with node ")); Serial.print((int)ir.node); Serial.println(F(" - NOT merged; treated as a separate node until confirmed")); }
      }
    }
  }
  if (id < 0) { loopRecovery(F("node memory full")); id = memNewNode(fp, type); if (id < 0) { enterError("maze memory full (MAX_NODES)"); return; } }

  // ---- update the graph
  Node& N = memNode(id);
  if (discovered && id >= 0) { N.hyp = hypFor; N.hypPrev = hypFor >= 0 ? dep : -1; N.chain = chainLen; }
  else if (!memReconcile(id, fp)) { Serial.println(F("note: new reading contradicts a stored exit")); stats.inconsistencies++; }
  if (link) {
    memNode(dep).ex[departQ].status = EX_EXPLORED; memNode(dep).ex[departQ].to = id; memNode(dep).ex[departQ].corners = edgeCorners; memNode(dep).ex[departQ].netQ = netQ;
    if (!(id == dep && backQ == departQ)) { N.ex[backQ].status = EX_EXPLORED; N.ex[backQ].to = dep; N.ex[backQ].corners = edgeCorners; N.ex[backQ].netQ = -netQ; }
    loopHistoryAdd(dep, departQ, id);
  }
  N.visits++;
  // ---- confirm a hypothesis chain (several consecutive consistent nodes) -> merge atomically
  if (discovered && N.hyp >= 0 && N.chain >= CONFIRM_STEPS) {
    int8_t from[8], to[8]; uint8_t n = 0; int8_t cur = id;
    while (cur >= 0 && memNode(cur).hyp >= 0 && n < 8) { from[n] = cur; to[n] = memNode(cur).hyp; n++; cur = memNode(cur).hypPrev; }
    if (memMergeMany(from, to, n)) {
      for (uint8_t i = 0; i < n; i++) { stats.merges++; emit(SEV_MERGED, from[i], memFind(to[i])); }
      Serial.print(F("HYPOTHESIS CONFIRMED over ")); Serial.print((int)n); Serial.println(F(" consecutive nodes: merged"));
      id = memFind(id); stats.loopClosures++;
    } else { Serial.println(F("HYPOTHESIS REJECTED: merge would contradict the map")); memNode(id).hyp = -1; }
  }
  id = memFind(id); curNode = id;

  // ---- progress / loop watch
  if (discovered) noDiscovery = 0; else noDiscovery++;
  if (loopHistoryRepeated()) { stats.loopsSuspected++; Serial.println(F("ROUTE HISTORY: same sequence of intersections seen again")); }
  if (noDiscovery > NO_DISCOVERY_LIMIT || memNode(id).visits > VISIT_LIMIT) { loopRecovery(F("repeatedly returning without finding anything new")); id = memFind(id); curNode = id; }

  // ---- choose where to go
  int8_t q = chooseExit(id, hq);
  if (q < 0) { enterComplete(); return; }
  Serial.print(F("DECISION: leave through world quadrant ")); Serial.print((int)q);
  uint8_t delta = ((uint8_t)q - hq) & 3;
  Serial.println(delta == 0 ? F(" (straight on)") : delta == 1 ? F(" (turn right)") : delta == 3 ? F(" (turn left)") : F(" (turn around)"));
  logLine("DECIDE", "node=%d quadrant=%d heading_quadrant=%d delta=%d", (int)id, (int)q, (int)hq, (int)delta);
  Node& M = memNode(id);
  if (M.ex[q].status == EX_UNEXPLORED) { M.ex[q].status = EX_EXPLORED; M.ex[q].to = TO_PENDING; }
  departNode = id; departQ = (uint8_t)q; edgeCorners = 0; edgeMoveMs = 0;
  if (!turnToQuadrant(hq, (uint8_t)q)) return;
  departHeading = headingDeg();
  resumeFollowing();
}

// ------------------------------------------------------------------ arrival (stop, measure, classify)
static void arrive() {
  setState(SM_ARRIVED); motorStop(); delayMs(MOTOR_SETTLE_MS);
  headingZeroRateUpdate();                                    // stationary: refine gyro bias
  sensorsFillWindow();                                        // several fresh readings -> stable fingerprint
  if (emergencyStopLatched()) { setState(SM_STOPPED); return; }
  headingSnap();
  // The stopped robot is not moving through a hysteresis band, so decide side walls with a plain midpoint rule.
  // (The held "open/wall" state can be stale: e.g. 13 cm from a wall while the previous state was OPEN.)
  WallView v = sensorsView();
  for (uint8_t d = DIR_LEFT; d <= DIR_RIGHT; d++)
    if (v.distValid[d]) v.state[d] = v.dist[d] <= 0.5f * (SENSOR_CFG[d].wallCm + SENSOR_CFG[d].openCm) ? WS_WALL : WS_OPEN;
  WallState F_ = v.state[DIR_FRONT], L_ = v.state[DIR_LEFT], R_ = v.state[DIR_RIGHT];
  if (F_ == WS_UNKNOWN || L_ == WS_UNKNOWN || R_ == WS_UNKNOWN) { enterError("ultrasonic sensors unusable at a decision point"); return; }
  bool lOpen = L_ == WS_OPEN, rOpen = R_ == WS_OPEN;
  uint8_t hq = headingQuadrant();
  if (departNode >= 0 && F_ == WS_OPEN && !lOpen && !rOpen) { resumeFollowing(); return; }   // opening vanished again
  (void)hq;
  processNode(v);
}

// ------------------------------------------------------------------ driving between nodes
static void followTick() {
  sensorsReadAll();
  if (emergencyStopLatched()) { setState(SM_STOPPED); return; }
  uint32_t now = nowMs(); edgeMoveMs += now - lastTickMs; lastTickMs = now;
  const WallView& v = sensorsView();
  updateTrackers(v, now);
  if (v.state[DIR_FRONT] == WS_UNKNOWN) {                      // never drive blind
    motorStop();
    if (++frontInvalidTicks > 12) enterError("front sensor invalid");
    delayMs(SENSOR_INTERVAL_MS); return;
  }
  frontInvalidTicks = 0;
  if (v.state[DIR_FRONT] == WS_WALL) { arrive(); return; }
  bool conf = trk[0].confirmed || trk[1].confirmed;
  bool pend = (trk[0].active && !trk[0].confirmed) || (trk[1].active && !trk[1].confirmed);
  if (conf && !pend) { Serial.println(F("OPENING DETECTED: stopping to fingerprint this intersection")); arrive(); return; }
  float base = (v.distValid[DIR_FRONT] && v.dist[DIR_FRONT] < FRONT_SLOW_CM) ? SLOW_SPEED_PCT : BASE_SPEED_PCT;
  float c = wallCenteringCorrectionPct(v);
  setMotorSpeeds(base + c, base - c);
  delayMs(SENSOR_INTERVAL_MS);
}

// ------------------------------------------------------------------ public API
void smartInit() { st = SM_INITIALISING; outcome = "RUNNING"; }
void smartHalt() { motorStop(); platformSetTickHook(0); if (st != SM_ERROR && st != SM_COMPLETE) { st = SM_STOPPED; outcome = "STOPPED"; } }

static void initialise() {
  const char* why = "";
  Serial.println(F("=== V2 SMART maze solver (MPU + fingerprints + maze graph) ==="));
  motorsInit(); sensorsInit(); motorStop();
  if (!sensorsConfigOk(&why)) { enterError("bad sensor configuration"); return; }
  if (!imuInit()) { enterError("MPU not found / not responding"); return; }
  Serial.println(F("Calibrating gyro - keep the robot still..."));
  platformSetTickHook(0);
  if (!headingCalibrate()) { enterError("gyro calibration failed (robot moving or MPU noisy)"); return; }
  platformSetTickHook(headingUpdate);                         // from now on the heading is integrated continuously
  memset(&stats, 0, sizeof(stats)); memReset(); loopHistoryReset();
  curNode = departNode = -1; noDiscovery = 0; backtracking = false; outcome = "RUNNING";
  arrive();                                                    // the start position is the first node
}

void smartStep() {
  platformPoll();
  if (emergencyStopLatched()) {
    if (!estopHandled) { estopHandled = true; motorStop(); Serial.println(F("EMERGENCY STOP")); outcome = "EMERGENCY STOP"; st = SM_STOPPED; }
    if (platformResetRequested()) { emergencyStopClear(); estopHandled = false; st = SM_INITIALISING; }
    return;
  }
  if (platformResetRequested() && (st == SM_STOPPED || st == SM_ERROR || st == SM_COMPLETE)) st = SM_INITIALISING;
  switch (st) {
    case SM_INITIALISING: initialise(); break;
    case SM_FOLLOWING:    followTick(); break;
    default: motorStop(); break;                               // COMPLETE / ERROR / STOPPED
  }
}
