#include "motor_control.h"
#include "data_log.h"

static float cmdL = 0, cmdR = 0;
static bool  estopLatched = false;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

#if !SIMULATION_MODE
// The ONLY place that touches motor pins. One L298N channel: IN1/IN2 set direction, ENA/ENB (if
// wired, en != PIN_NONE) set speed. Without an enable pin the channel runs at full speed or stops.
static void writeChannel(const MotorChannelPins& c, float pct) {
  if (pct > 0.5f)       { digitalWrite(c.in1, HIGH); digitalWrite(c.in2, LOW); }
  else if (pct < -0.5f) { digitalWrite(c.in1, LOW);  digitalWrite(c.in2, HIGH); }
  else                  { digitalWrite(c.in1, LOW);  digitalWrite(c.in2, LOW); if (c.en != PIN_NONE) analogWrite(c.en, 0); return; }
  if (c.en == PIN_NONE) return;                       // no speed control: full speed in the chosen direction
  float mag = fabsf(pct) / 100.0f;
  int pwm = MOTOR_MIN_PWM + (int)((PWM_MAX - MOTOR_MIN_PWM) * mag);
  analogWrite(c.en, pwm > PWM_MAX ? PWM_MAX : pwm);
}
// One side = both of its motors (two channels on the same L298N), driven together.
static void writeSide(const MotorChannelPins* chans, float pct, bool reversed) {
  if (reversed) pct = -pct;
  writeChannel(chans[0], pct);
  writeChannel(chans[1], pct);
}
#endif

void motorsInit() {
#if !SIMULATION_MODE
  const MotorChannelPins* sides[2] = { LEFT_MOTOR_CHANNELS, RIGHT_MOTOR_CHANNELS };
  for (uint8_t s = 0; s < 2; s++) for (uint8_t i = 0; i < 2; i++) {
    const MotorChannelPins& c = sides[s][i];
    pinMode(c.in1, OUTPUT); digitalWrite(c.in1, LOW);
    pinMode(c.in2, OUTPUT); digitalWrite(c.in2, LOW);
    if (c.en != PIN_NONE) { pinMode(c.en, OUTPUT); digitalWrite(c.en, LOW); }
  }
  pinMode(PIN_ESTOP_BUTTON, INPUT_PULLUP);
#endif
  cmdL = cmdR = 0;
}

void setMotorSpeeds(float l, float r) {
  if (estopLatched) l = r = 0;
  l = clampf(l, -100, 100); r = clampf(r, -100, 100);
  if (l != cmdL || r != cmdR) logLine("MOTOR", "L=%.1f R=%.1f", l, r);   // every change of commanded speed
  cmdL = l; cmdR = r;
#if !SIMULATION_MODE
  float tl = (l == 0) ? 0 : clampf(l + LEFT_MOTOR_TRIM_PCT * (l > 0 ? 1 : -1), -100, 100);
  float tr = (r == 0) ? 0 : clampf(r + RIGHT_MOTOR_TRIM_PCT * (r > 0 ? 1 : -1), -100, 100);
  writeSide(LEFT_MOTOR_CHANNELS, tl, LEFT_MOTOR_REVERSED);
  writeSide(RIGHT_MOTOR_CHANNELS, tr, RIGHT_MOTOR_REVERSED);
#endif
}

void motorForward(float pct) { setMotorSpeeds(pct, pct); }
void motorPivot(int8_t sign, float pct) { setMotorSpeeds(sign * pct, -sign * pct); }
void motorStop() { setMotorSpeeds(0, 0); }

void emergencyStop() {
  if (!estopLatched) logLine("ESTOP", "latched");          // logged once per press, not every poll
  estopLatched = true; setMotorSpeeds(0, 0);
}
bool emergencyStopLatched() { return estopLatched; }
void emergencyStopClear() {
  if (estopLatched) logLine("ESTOP", "cleared");
  estopLatched = false;
}
float motorCmdLeft() { return cmdL; }
float motorCmdRight() { return cmdR; }
