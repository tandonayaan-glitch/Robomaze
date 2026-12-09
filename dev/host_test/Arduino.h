// Minimal Arduino API shim so the sketch compiles & runs on a PC (host_test only).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
typedef uint8_t byte;
#define PROGMEM
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LOW 0
#define HEX 16
#define DEC 10
#define HIGH 1
class __FlashStringHelper;
#define F(x) (reinterpret_cast<const __FlashStringHelper*>(x))
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t, uint8_t) {}
inline int digitalRead(uint8_t) { return HIGH; }
inline void analogWrite(uint8_t, int) {}
inline void delayMicroseconds(unsigned int) {}
inline unsigned long pulseIn(uint8_t, uint8_t, unsigned long) { return 0; }
unsigned long millis();
unsigned long micros();
inline void delay(unsigned long) {}
struct SerialShim {
  bool enabled = false;
  void begin(long) {}
  int available() { return 0; }
  int read() { return -1; }
  void print(const char* s) { if (enabled) fputs(s, stdout); }
  void print(const __FlashStringHelper* s) { print(reinterpret_cast<const char*>(s)); }
  void print(char c) { if (enabled) putchar(c); }
  void print(int v) { if (enabled) printf("%d", v); }
  void print(unsigned v) { if (enabled) printf("%u", v); }
  void print(long v) { if (enabled) printf("%ld", v); }
  void print(unsigned long v) { if (enabled) printf("%lu", v); }
  void print(double v, int d = 2) { if (enabled) printf("%.*f", d, v); }
  template <class T> void println(T v) { print(v); if (enabled) putchar('\n'); }
  void println(double v, int d) { print(v, d); if (enabled) putchar('\n'); }
  void println() { if (enabled) putchar('\n'); }
  void print(int v, int base) { if (enabled) { if (base == 16) printf("%x", v); else printf("%d", v); } }
  void println(int v, int base) { print(v, base); if (enabled) putchar('\n'); }
};
extern SerialShim Serial;
