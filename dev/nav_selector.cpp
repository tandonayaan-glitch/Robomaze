#include "nav_selector.h"
#include "maze_original.h"
#include "maze_smart.h"
#include "motor_control.h"
#include "platform.h"
#include "data_log.h"
#include "display.h"

// Exactly one algorithm is active. The inactive one is halted and is never stepped.
static uint8_t active = 1;

void navInit(uint8_t algo) {
  static bool displayStarted = false;
  if (!displayStarted) {                       // once: OLED status screen, and the log feeds it
    displayStarted = true;
    displayInit();
    logSetLineHook(displayPushLog);
  }
  platformSetTickHook(0);
  motorStop();
  active = (algo == 2) ? 2 : 1;
  logLine("NAV", "start algorithm=%d", (int)active);
  if (active == 1) origInit(); else smartInit();
}

bool navSwitch(uint8_t algo) {
  if (algo != 1 && algo != 2) return false;
  if (algo == active) return true;
  if (!navFinished() && !emergencyStopLatched()) { Serial.println(F("SWITCH REFUSED: stop the robot first (send 'x')")); return false; }
  origHalt(); smartHalt(); emergencyStopClear();
  Serial.print(F("SWITCHING to algorithm ")); Serial.println((int)algo);
  logLine("NAV", "switch to algorithm=%d", (int)algo);
  navInit(algo);
  return true;
}

void navStep() {
  displayService();                            // throttled: redraws the status page only now and then
  uint8_t req = platformAlgoRequested();
  if (req) navSwitch(req);
  if (active == 1) origStep(); else smartStep();
}

bool        navFinished()  { return active == 1 ? origFinished() : smartFinished(); }
uint8_t     navActive()    { return active; }
const char* navStateName() { return active == 1 ? origStateName() : smartStateName(); }
const char* navOutcome()   { return active == 1 ? origOutcome() : smartOutcome(); }
