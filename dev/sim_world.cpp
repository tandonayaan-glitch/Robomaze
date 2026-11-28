#include "sim_world.h"
#include "motor_control.h"

#include "sim_mazes.h"

static SimParams P;
static const SimMazeDef* maze = &SIM_MAZES[0];
static float x, y, yaw;                 // cm, cm, degrees clockwise from "up" on the map
static uint32_t tMs;
static bool goal, inCollision;
static uint16_t collisions;
static float travel, trueRate, bias;
static uint32_t rng;

SimParams& simParams() { return P; }
uint8_t simMazeCount() { return SIM_MAZE_COUNT; }
const char* simMazeName(uint8_t i) { return SIM_MAZES[i].name; }
bool simMazeHasGoal(uint8_t i) { return SIM_MAZES[i].hasGoal; }
uint32_t simNowMs() { return tMs; }
bool simGoalReached() { return goal; }
uint16_t simCollisions() { return collisions; }
float simTravelCm() { return travel; }
void simMazeInfo(int& w, int& h) { w = maze->w; h = maze->h; }

static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static float urand() { return (rnd() & 0xFFFFFF) / 16777216.0f; }          // [0,1)
static float srand_(float a) { return (urand() * 2.0f - 1.0f) * a; }        // [-a,a)

static char cellAt(int cx, int cy) {
  if (cx < 0 || cy < 0 || cx >= maze->w || cy >= maze->h) return '#';
  return maze->rows[cy][cx];
}
bool simCellOpen(int cx, int cy) { return cellAt(cx, cy) != '#'; }
static bool wallAt(float px, float py) { return cellAt((int)floorf(px / SIM_CELL_CM), (int)floorf(py / SIM_CELL_CM)) == '#'; }

void simTruthCell(int& cx, int& cy) { cx = (int)floorf(x / SIM_CELL_CM); cy = (int)floorf(y / SIM_CELL_CM); }

void simInit(uint8_t idx, uint32_t seed) {
  if (idx >= SIM_MAZE_COUNT) idx = 0;
  maze = &SIM_MAZES[idx];
  for (int cy = 0; cy < maze->h; cy++)
    for (int cx = 0; cx < maze->w; cx++)
      if (maze->rows[cy][cx] == 'S') { x = (cx + 0.5f) * SIM_CELL_CM; y = (cy + 0.5f) * SIM_CELL_CM; }
  yaw = maze->startHeading * 90.0f;
  tMs = 0; goal = false; inCollision = false; collisions = 0; travel = 0; trueRate = 0;
  rng = seed ? seed : 1; bias = P.gyroBiasDps;
}

static bool robotHitsWall(float px, float py) {
  float r = P.robotRadiusCm;
  return wallAt(px + r, py) || wallAt(px - r, py) || wallAt(px, py + r) || wallAt(px, py - r);
}

void simAdvance(uint32_t dtMs) {
  float dt = dtMs / 1000.0f;
  float l = motorCmdLeft(), r = motorCmdRight();
  // pivot rotation: calibrated so that +/-TURN_SPEED_PCT for TURN_90_MS gives 90 degrees (before turnRateErr)
  float dpsPerPct = (90000.0f / TURN_90_MS) / TURN_SPEED_PCT * (1.0f + P.turnRateErrPct / 100.0f);
  trueRate = 0;
  if (l * r < 0) { trueRate = 0.5f * (l - r) * dpsPerPct; yaw += trueRate * dt; }
  // translation (+ kinematic lateral steering from a wheel-speed difference)
  if (l * r >= 0) {
    float avg = 0.5f * (l + r);
    float dist = avg / 100.0f * FULL_SPEED_CM_PER_S * dt;
    if (dist != 0) {
      float lat = (l - r) / 100.0f * dist * P.steerGain;
      float a = yaw * 0.0174532925f;
      float fx = sinf(a), fy = -cosf(a), rx = -fy, ry = fx;     // forward and right vectors
      float nx = x + fx * dist + rx * lat, ny = y + fy * dist + ry * lat;
      if (robotHitsWall(nx, ny)) { if (!inCollision) { collisions++; inCollision = true; } }
      else { inCollision = false; travel += fabsf(dist); x = nx; y = ny; }
    }
  }
  bias += srand_(1.0f) * P.gyroBiasWalk * sqrtf(dt) * 1.7f;
  tMs += dtMs;
  if (cellAt((int)floorf(x / SIM_CELL_CM), (int)floorf(y / SIM_CELL_CM)) == 'G') goal = true;
}

float simReadDistance(Dir d) {
  static const float OFFSET[4] = { 0.0f, -90.0f, 90.0f, 180.0f };   // F, L, R, B (clockwise-positive yaw)
  float a = (yaw + OFFSET[d]) * 0.0174532925f;
  float dx = sinf(a), dy = -cosf(a), dist = 0;
  while (dist < SENSOR_MAX_VALID_CM) {
    if (wallAt(x + dx * dist, y + dy * dist)) break;
    dist += 0.5f;
  }
  if (dist >= SENSOR_MAX_VALID_CM) dist = SENSOR_MAX_VALID_CM;
  float u = urand();
  if (u < P.dropoutProb) return -1.0f;
  if (u < P.dropoutProb + P.spikeProb) return 3.0f + urand() * 150.0f;
  float out = dist + srand_(P.noiseCm);
  if (dist >= SENSOR_MAX_VALID_CM) return SENSOR_MAX_VALID_CM;   // no echo => sensor reports max range
  return out < SENSOR_MIN_VALID_CM ? SENSOR_MIN_VALID_CM : out;
}

bool simReadGyroZ(float& dps) { dps = trueRate + bias + srand_(P.gyroNoiseDps); return true; }

void simPose(float& px, float& py, float& pyaw) { px = x; py = y; pyaw = yaw; }
