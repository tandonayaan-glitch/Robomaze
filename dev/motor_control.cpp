#include "motor_control.h"
#include "data_log.h"

static float cmdL = 0, cmdR = 0;
static bool  estopLatched = false;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

#if !SIMULATION_MODE
// The ONLY place that touches motor pins. TEMPORARY driver assumption: DIR_A/DIR_B + PWM per motor.
static void writeMotorRaw(uint8_t a, uint8_t b, uint8_t pwmPin, float pct, bool reversed) {
  if (reversed) pct = -pct;
  if (pct > 0.5f)       { digitalWrite(a, HIGH); digitalWrite(b, LOW); }
  else if (pct < -0.5f) { digitalWrite(a, LOW);  digitalWrite(b, HIGH); }
  else                  { digitalWrite(a, LOW);  digitalWrite(b, LOW); analogWrite(pwmPin, 0); return; }
  float mag = fabsf(pct) / 100.0f;
  int pwm = MOTOR_MIN_PWM + (int)((PWM_MAX - MOTOR_MIN_PWM) * mag);
  analogWrite(pwmPin, pwm > PWM_MAX ? PWM_MAX : pwm);
}
#endif

void motorsInit() {
#if !SIMULATION_MODE
  uint8_t pins[] = { PIN_LEFT_MOTOR_DIR_A, PIN_LEFT_MOTOR_DIR_B, PIN_LEFT_MOTOR_PWM,
                     PIN_RIGHT_MOTOR_DIR_A, PIN_RIGHT_MOTOR_DIR_B, PIN_RIGHT_MOTOR_PWM };
  for (uint8_t i = 0; i < 6; i++) { pinMode(pins[i], OUTPUT); digitalWrite(pins[i], LOW); }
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
  writeMotorRaw(PIN_LEFT_MOTOR_DIR_A, PIN_LEFT_MOTOR_DIR_B, PIN_LEFT_MOTOR_PWM, tl, LEFT_MOTOR_REVERSED);
  writeMotorRaw(PIN_RIGHT_MOTOR_DIR_A, PIN_RIGHT_MOTOR_DIR_B, PIN_RIGHT_MOTOR_PWM, tr, RIGHT_MOTOR_REVERSED);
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
