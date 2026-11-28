// Test glue: lets run_sim drive a generated single-file sketch (V1.ino or V2.ino) through the same navInit/navStep API.
// Build: ./build_single.sh        (never part of the robot sketch)
#include <Arduino.h>
#include <stdint.h>
#ifdef SINGLE_V1
void origInit(); void origStep(); bool origFinished(); const char* origOutcome();
void navInit(uint8_t) { origInit(); } void navStep() { origStep(); }
bool navFinished() { return origFinished(); } const char* navOutcome() { return origOutcome(); }
#else
void smartInit(); void smartStep(); bool smartFinished(); const char* smartOutcome();
void navInit(uint8_t) { smartInit(); } void navStep() { smartStep(); }
bool navFinished() { return smartFinished(); } const char* navOutcome() { return smartOutcome(); }
#endif
