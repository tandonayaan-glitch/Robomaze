#include "platform.h"
#include "motor_control.h"
#include "sim_world.h"
#include "data_log.h"

static void (*tickHook)() = 0;
static bool    resetReq = false;
static uint8_t algoReq = 0;
static uint32_t rngState = 2463534242u;
static const uint8_t POLL_STEP_MS = 2;

void platformSeed(uint32_t s) { rngState = s ? s : 2463534242u; }
uint32_t platformRand() { rngState ^= rngState << 13; rngState ^= rngState >> 17; rngState ^= rngState << 5; return rngState; }

void platformInit() {
  Serial.begin(SERIAL_BAUD);
  logInit();                                   // flash log: opened here so every run is recorded
}
void platformSetTickHook(void (*fn)()) { tickHook = fn; }
bool platformResetRequested() { bool r = resetReq; resetReq = false; return r; }
uint8_t platformAlgoRequested() { uint8_t a = algoReq; algoReq = 0; return a; }

uint32_t nowMs() {
#if SIMULATION_MODE
  return simNowMs();
#else
  return millis();
#endif
}
uint32_t nowUs() {
#if SIMULATION_MODE
  return simNowMs() * 1000UL;
#else
  return micros();
#endif
}

void platformPoll() {
#if !SIMULATION_MODE
  if (digitalRead(PIN_ESTOP_BUTTON) == LOW) emergencyStop();
#endif
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == 'x' || c == 'X') emergencyStop();
    else if (c == 'r' || c == 'R') resetReq = true;
    else if (c == '1') algoReq = 1;
    else if (c == '2') algoReq = 2;
    // log commands: only while stopped, because reading/erasing flash takes time and motors must not run then
    else if (c == 'l' || c == 'L') {
      if (emergencyStopLatched()) logDumpToSerial();
      else Serial.println(F("LOG DUMP REFUSED: stop the robot first (send 'x')"));
    }
    else if (c == 'K') {
      if (emergencyStopLatched()) logErase();
      else Serial.println(F("LOG ERASE REFUSED: stop the robot first (send 'x')"));
    }
  }
  if (tickHook) tickHook();
}

void delayMs(uint32_t ms) {
  uint32_t end = nowMs() + ms;
  while (nowMs() < end) {
    uint32_t left = end - nowMs();
    uint32_t step = left < POLL_STEP_MS ? left : POLL_STEP_MS;
#if SIMULATION_MODE
    simAdvance(step);
#else
    delay(step);
#endif
    platformPoll();
    if (emergencyStopLatched()) return;     // callers re-check the latch
  }
}
