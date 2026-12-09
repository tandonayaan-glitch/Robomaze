// Wire shim: lets the real-hardware code path (SIMULATION_MODE=0) be compile-checked on a PC.
#pragma once
#include <stdint.h>
struct TwoWire { void begin() {} void begin(int, int) {} void setClock(uint32_t) {} void beginTransmission(int) {} int write(uint8_t) { return 1; }
  uint8_t endTransmission(bool = true) { return 0; } int requestFrom(int, int n) { return n; } int read() { return 0; } };
static TwoWire Wire;
