// platform.h - time, delays, serial commands. In SIMULATION_MODE time is virtual and delayMs()
// advances the simulated world.  All blocking waits in the project go through delayMs().
#pragma once
#include "sensor_config.h"

void     platformInit();
uint32_t nowMs();
uint32_t nowUs();
void     delayMs(uint32_t ms);                 // polls e-stop / serial / tick hook every step
void     platformPoll();                       // also callable on its own
void     platformSetTickHook(void (*fn)());    // called every poll step (V2 integrates the gyro here)
bool     platformResetRequested();             // serial 'r'  (cleared when read)
uint8_t  platformAlgoRequested();              // serial '1' / '2' (0 = none; cleared when read)
uint32_t platformRand();                       // small deterministic PRNG
void     platformSeed(uint32_t s);
