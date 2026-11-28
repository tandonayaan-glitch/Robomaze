// =============================================================================
//  maze_original.cpp - VERSION 1 (ORIGINAL maze solver)
//
//  Rules implemented exactly as specified for V1:
//   A/B  front blocked: both sides walls => 180 (dead end); one side open => turn there; both => preference
//   C    front clear => keep moving, keep watching front/left/right continuously
//   D/E  side opening confirmed (deep enough AND wide enough) => turn into it
//   7    all four blocked (needs rear sensor) => ERROR
//  Opening WIDTH is judged from travel estimated as (commanded speed x time): open-loop, no encoders.
// =============================================================================
#include "maze_original.h"
#include "sensor_manager.h"
#include "motor_control.h"
#include "platform.h"

// ------------------------------- V1 TUNING (example values) -------------------
static const float    MIN_OPENING_WIDTH_CM   = 12.0f;  // opening must be this long (estimated) to be valid
static const float    OPENING_EXTRA_TRAVEL_CM= 0.0f;   // extra travel before turning (centre the pivot; add sensor-to-axle offset)
static const float    PROGRESS_MIN_CM        = 5.0f;   // travel that counts as "progress" between turns
static const uint8_t  MAX_TURNS_NO_PROGRESS  = 6;      // endless-turn protection
static const uint8_t  MAX_REPEATED_DEAD_ENDS = 1;      // dead ends in a row without progress
static const uint16_t TURN_POLL_MS           = 2;
static const float    TURN_TIMEOUT_FACTOR    = 2.0f;

enum OrigState : uint8_t { ST_INITIALISING, ST_READING_SENSORS, ST_MOVING_FORWARD, ST_TURNING_LEFT,
                           ST_TURNING_RIGHT, ST_TURNING_AROUND, ST_DEAD_END, ST_ERROR, ST_STOPPED };
enum Action : uint8_t { ACT_FORWARD, ACT_TURN_LEFT, ACT_TURN_RIGHT, ACT_TURN_AROUND, ACT_ERROR };
enum Reason : uint8_t { R_CLEAR, R_DEAD_END, R_FRONT_BLOCKED_BOTH_OPEN, R_FRONT_BLOCKED_LEFT_OPEN,
                        R_FRONT_BLOCKED_RIGHT_OPEN, R_OPENING_RIGHT, R_OPENING_LEFT, R_WAIT_PREFERRED,
                        R_ALL_BLOCKED, R_FRONT_INVALID, R_SIDES_UNKNOWN };

struct Perception {
  WallState wall[DIR_COUNT];
  float dist[DIR_COUNT]; bool distValid[DIR_COUNT];
  bool confirmed[2], pending[2];     // index 0 = left, 1 = right
};
struct Decision { Action action; Reason reason; };
struct Tracker { bool armed, active, confirmed; float startOdom; };

static OrigState st = ST_INITIALISING;
static Tracker trk[2];
static float odom = 0, odomSinceTurn = 0;
static uint32_t lastOdomMs = 0;
static bool needFlush = true;
static uint8_t turnsNoProgress = 0, deadEndsNoProgress = 0;
static const char* outcome = "RUNNING";
static Decision pendingDecision;
static bool estopHandled = false;

static const bool PREFER_LEFT = (NAV_PREFER_LEFT != 0);

// ------------------------------- text helpers ---------------------------------
const char* origStateName() {
  switch (st) {
    case ST_INITIALISING: return "INITIALISING"; case ST_READING_SENSORS: return "READING_SENSORS";
    case ST_MOVING_FORWARD: return "MOVING_FORWARD"; case ST_TURNING_LEFT: return "TURNING_LEFT";
    case ST_TURNING_RIGHT: return "TURNING_RIGHT"; case ST_TURNING_AROUND: return "TURNING_AROUND";
    case ST_DEAD_END: return "DEAD_END"; case ST_ERROR: return "ERROR"; default: return "STOPPED";
  }
}
const char* origOutcome() { return outcome; }
bool origFinished() { return st == ST_STOPPED || st == ST_ERROR; }

static const __FlashStringHelper* reasonText(Reason r) {
  switch (r) {
    case R_CLEAR: return F("front clear, no valid side opening");
    case R_DEAD_END: return F("front and both sides blocked (dead end)");
    case R_FRONT_BLOCKED_BOTH_OPEN: return F("front blocked, both sides open: using preference");
    case R_FRONT_BLOCKED_LEFT_OPEN: return F("front blocked, only left open");
    case R_FRONT_BLOCKED_RIGHT_OPEN: return F("front blocked, only right open");
    case R_OPENING_RIGHT: return F("valid right opening while front clear");
    case R_OPENING_LEFT: return F("valid left opening while front clear");
    case R_WAIT_PREFERRED: return F("other side opening still being measured, waiting for preferred side");
    case R_ALL_BLOCKED: return F("all four directions blocked");
    case R_FRONT_INVALID: return F("front sensor invalid");
    default: return F("side sensors unusable");
  }
}
static void printState(WallState s, bool front) {
  Serial.println(s == WS_WALL ? (front ? F("BLOCKED") : F("WALL")) : (s == WS_OPEN ? F("OPEN") : F("UNKNOWN")));
}
static void printDist(const Perception& p, uint8_t d) { if (p.distValid[d]) { Serial.print(F("  (")); Serial.print(p.dist[d], 1); Serial.print(F(" cm)")); } }
static void printPerception(const Perception& p) {
  Serial.print(F("FRONT: ")); printState(p.wall[DIR_FRONT], true);
  Serial.print(F("LEFT: "));  if (p.confirmed[0]) Serial.println(F("OPENING DETECTED")); else printState(p.wall[DIR_LEFT], false);
  Serial.print(F("RIGHT: ")); if (p.confirmed[1]) Serial.println(F("OPENING DETECTED")); else printState(p.wall[DIR_RIGHT], false);
  Serial.print(F("BACK: "));  printState(p.wall[DIR_BACK], true);
}

// ------------------------------- error / state helpers -------------------------
static void setState(OrigState s) {
  if (emergencyStopLatched() && s != ST_STOPPED && s != ST_INITIALISING) return;
  st = s;
}
static void enterError(const char* msg) {
  motorStop(); outcome = msg;
  Serial.print(F("ERROR: ")); Serial.println(msg);
  st = ST_ERROR;
}

// ------------------------------- navigation decision (pure function) -----------
static Decision decide(const Perception& p) {
  Decision d = { ACT_FORWARD, R_CLEAR };
  WallState f = p.wall[DIR_FRONT], l = p.wall[DIR_LEFT], r = p.wall[DIR_RIGHT], b = p.wall[DIR_BACK];
  if (f == WS_UNKNOWN) { d.action = ACT_ERROR; d.reason = R_FRONT_INVALID; return d; }      // never drive blind
  bool lOpen = (l == WS_OPEN), rOpen = (r == WS_OPEN);
  if (f == WS_WALL) {                                                                      // priority 1
    if (b == WS_WALL && l == WS_WALL && r == WS_WALL) { d.action = ACT_ERROR; d.reason = R_ALL_BLOCKED; return d; }   // 7
    if (l == WS_WALL && r == WS_WALL) { d.action = ACT_TURN_AROUND; d.reason = R_DEAD_END; return d; }                // 2
    if (lOpen && rOpen) { d.action = PREFER_LEFT ? ACT_TURN_LEFT : ACT_TURN_RIGHT; d.reason = R_FRONT_BLOCKED_BOTH_OPEN; return d; }
    if (rOpen) { d.action = ACT_TURN_RIGHT; d.reason = R_FRONT_BLOCKED_RIGHT_OPEN; return d; }                        // 3
    if (lOpen) { d.action = ACT_TURN_LEFT;  d.reason = R_FRONT_BLOCKED_LEFT_OPEN;  return d; }
    d.action = ACT_ERROR; d.reason = R_SIDES_UNKNOWN; return d;
  }
  bool lc = p.confirmed[0], rc = p.confirmed[1];                                           // front clear
  int pref = PREFER_LEFT ? 0 : 1;                                                          // preferred side index
  bool prefConfirmed = pref == 0 ? lc : rc, otherConfirmed = pref == 0 ? rc : lc;
  if (otherConfirmed && !prefConfirmed && p.pending[pref]) { d.reason = R_WAIT_PREFERRED; return d; }   // consistent policy
  if (prefConfirmed) { d.action = pref == 0 ? ACT_TURN_LEFT : ACT_TURN_RIGHT; d.reason = pref == 0 ? R_OPENING_LEFT : R_OPENING_RIGHT; return d; }  // 4/5
  if (otherConfirmed) { d.action = pref == 0 ? ACT_TURN_RIGHT : ACT_TURN_LEFT; d.reason = pref == 0 ? R_OPENING_RIGHT : R_OPENING_LEFT; return d; }
  return d;                                                                                // 6
}

// ------------------------------- opening trackers ------------------------------
static void resetTrackers(bool disarmOpenSides) {
  for (uint8_t i = 0; i < 2; i++) {
    trk[i].active = trk[i].confirmed = false;
    WallState s = sensorsView().state[i == 0 ? DIR_LEFT : DIR_RIGHT];
    trk[i].armed = !(disarmOpenSides && s == WS_OPEN);     // an opening we are standing in is not a NEW opening
  }
}
static void updateTrackers() {
  for (uint8_t i = 0; i < 2; i++) {
    WallState s = sensorsView().state[i == 0 ? DIR_LEFT : DIR_RIGHT];
    Tracker& t = trk[i];
    if (s == WS_OPEN) {
      if (!t.armed) continue;
      if (!t.active) { t.active = true; t.startOdom = odom; }
      if (odom - t.startOdom >= MIN_OPENING_WIDTH_CM + OPENING_EXTRA_TRAVEL_CM) {
        if (!t.confirmed) { Serial.print(i == 0 ? F("LEFT") : F("RIGHT")); Serial.println(F(": OPENING DETECTED")); }
        t.confirmed = true;
      }
    } else {
      t.active = t.confirmed = false;
      if (s == WS_WALL) t.armed = true;                    // re-arm only after seeing a wall again
    }
  }
}
static void buildPerception(Perception& p) {
  const WallView& v = sensorsView();
  for (uint8_t d = 0; d < DIR_COUNT; d++) { p.wall[d] = v.state[d]; p.dist[d] = v.dist[d]; p.distValid[d] = v.distValid[d]; }
  for (uint8_t i = 0; i < 2; i++) { p.confirmed[i] = trk[i].confirmed; p.pending[i] = trk[i].active && !trk[i].confirmed; }
}
static void odometryUpdate() {
  uint32_t now = nowMs(); float dt = (now - lastOdomMs) / 1000.0f; lastOdomMs = now;
  float v = 0.5f * (motorCmdLeft() + motorCmdRight());        // open-loop estimate (no encoders)
  if (v > 0) { float cm = v / 100.0f * FULL_SPEED_CM_PER_S * dt; odom += cm; odomSinceTurn += cm; }
}

// ------------------------------- turning (open-loop timed) ---------------------
// EXTENSION POINT: replace the timed completion test with gyro/encoder feedback (V2 does this).
static bool executeTurn(int8_t sign, float deg) {
  motorStop(); delayMs(MOTOR_SETTLE_MS);
  uint32_t t0 = nowMs();
  uint32_t duration = (uint32_t)(TURN_90_MS * deg / 90.0f);
  uint32_t timeout = (uint32_t)(duration * TURN_TIMEOUT_FACTOR) + 50;
  motorPivot(sign, TURN_SPEED_PCT);
  bool ok = true;
  while (nowMs() - t0 < duration) {
    if (emergencyStopLatched()) { ok = false; break; }
    if (nowMs() - t0 > timeout) { ok = false; break; }
    delayMs(TURN_POLL_MS);
  }
  motorStop(); delayMs(MOTOR_SETTLE_MS);
  return ok && !emergencyStopLatched();
}
static void finishTurn(bool ok) {
  if (!ok) { if (emergencyStopLatched()) setState(ST_STOPPED); else enterError("turn timeout"); return; }
  odomSinceTurn = 0; needFlush = true; setState(ST_READING_SENSORS);
}

// ------------------------------- guards ----------------------------------------
static bool registerTurn(Action a) {
  if (odomSinceTurn >= PROGRESS_MIN_CM) { turnsNoProgress = 0; deadEndsNoProgress = 0; }
  turnsNoProgress++;
  if (a == ACT_TURN_AROUND) deadEndsNoProgress++;
  if (deadEndsNoProgress > MAX_REPEATED_DEAD_ENDS) { enterError("repeated dead ends without progress"); return false; }
  if (turnsNoProgress > MAX_TURNS_NO_PROGRESS) { enterError("endless turning loop (turns without progress)"); return false; }
  return true;
}

// ------------------------------- state handlers --------------------------------
static void stateInitialising() {
  const char* why = "";
  Serial.println(F("=== V1 ORIGINAL maze solver ==="));
  motorsInit(); sensorsInit(); motorStop();
  if (!sensorsConfigOk(&why)) { enterError("bad sensor configuration"); return; }
  odom = odomSinceTurn = 0; turnsNoProgress = deadEndsNoProgress = 0; needFlush = true; outcome = "RUNNING";
  setState(ST_READING_SENSORS);
}

static void stateReading() {
  motorStop();
  if (needFlush) sensorsFlush();
  sensorsFillWindow();
  if (emergencyStopLatched()) { setState(ST_STOPPED); return; }
  if (needFlush) { resetTrackers(true); needFlush = false; }
  Perception p; buildPerception(p);
  Decision d = decide(p);
  Serial.println(F("----")); printPerception(p);
  Serial.print(F("DECISION: "));
  switch (d.action) {
    case ACT_FORWARD: Serial.println(F("GO FORWARD")); break; case ACT_TURN_LEFT: Serial.println(F("TURN LEFT")); break;
    case ACT_TURN_RIGHT: Serial.println(F("TURN RIGHT")); break; case ACT_TURN_AROUND: Serial.println(F("TURN AROUND")); break;
    default: Serial.println(F("ERROR")); break;
  }
  Serial.print(F("WHY: ")); Serial.println(reasonText(d.reason));
  pendingDecision = d;
  switch (d.action) {
    case ACT_FORWARD: Serial.println(F("ACTION: RESUME FORWARD MOVEMENT")); lastOdomMs = nowMs(); setState(ST_MOVING_FORWARD); break;
    case ACT_TURN_LEFT:   if (registerTurn(d.action)) setState(ST_TURNING_LEFT); break;
    case ACT_TURN_RIGHT:  if (registerTurn(d.action)) setState(ST_TURNING_RIGHT); break;
    case ACT_TURN_AROUND: if (registerTurn(d.action)) setState(ST_DEAD_END); break;
    default:
      enterError(d.reason == R_ALL_BLOCKED ? "all directions blocked (sensor or logic error)" :
                 d.reason == R_FRONT_INVALID ? "front sensor invalid" : "side sensors unusable at a decision point");
  }
}

static void stateMoving() {
  sensorsReadAll(); odometryUpdate(); updateTrackers();
  if (emergencyStopLatched()) { setState(ST_STOPPED); return; }
  Perception p; buildPerception(p);
  Decision d = decide(p);
  if (d.action == ACT_FORWARD) {
    const WallView& v = sensorsView();
    float base = (v.distValid[DIR_FRONT] && v.dist[DIR_FRONT] < FRONT_SLOW_CM) ? SLOW_SPEED_PCT : BASE_SPEED_PCT;
    float c = wallCenteringCorrectionPct(v);
    setMotorSpeeds(base + c, base - c);
    delayMs(SENSOR_INTERVAL_MS);
    return;
  }
  motorStop();                                              // stop BEFORE evaluating / turning
  Serial.println(F("ACTION: STOP MOTORS"));
  needFlush = false; setState(ST_READING_SENSORS);          // re-read on a stopped robot, then decide
}

static void stateTurning(int8_t sign, float deg) {
  Serial.print(F("ACTION: ROTATE ")); Serial.print((int)deg); Serial.print(F(" DEGREES "));
  Serial.println(deg > 100 ? F("AROUND") : (sign > 0 ? F("RIGHT") : F("LEFT")));
  finishTurn(executeTurn(sign, deg));
}

// ------------------------------- public API -------------------------------------
void origInit() { st = ST_INITIALISING; outcome = "RUNNING"; }
void origHalt() { motorStop(); if (st != ST_ERROR) { st = ST_STOPPED; outcome = "STOPPED"; } }

void origStep() {
  platformPoll();
  if (emergencyStopLatched()) {
    if (!estopHandled) { estopHandled = true; motorStop(); Serial.println(F("EMERGENCY STOP")); outcome = "EMERGENCY STOP"; st = ST_STOPPED; }
    if (platformResetRequested()) { emergencyStopClear(); estopHandled = false; st = ST_INITIALISING; }
    return;
  }
  if (platformResetRequested() && (st == ST_STOPPED || st == ST_ERROR)) st = ST_INITIALISING;
  switch (st) {
    case ST_INITIALISING:     stateInitialising(); break;
    case ST_READING_SENSORS:  stateReading(); break;
    case ST_MOVING_FORWARD:   stateMoving(); break;
    case ST_TURNING_LEFT:     stateTurning(-1, 90); break;
    case ST_TURNING_RIGHT:    stateTurning(+1, 90); break;
    case ST_DEAD_END:         Serial.println(F("DEAD END: three directions blocked")); setState(ST_TURNING_AROUND); break;
    case ST_TURNING_AROUND:   stateTurning(+1, 180); break;
    default: motorStop(); break;                            // ERROR / STOPPED: motors stay off
  }
}
