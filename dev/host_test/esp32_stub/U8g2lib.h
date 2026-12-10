// U8g2lib.h - PC stub of the U8g2 API used by display.cpp, ONLY for compile-checking the hardware
// path on a PC (g++ -c -I esp32_stub). The real library comes from the Arduino Library Manager.
#pragma once
#include <stdint.h>
#include <stddef.h>
#define U8G2_R0 0
#define U8X8_PIN_NONE 255
extern const uint8_t u8g2_font_6x10_tf[];
class U8G2_SH1106_128X64_NONAME_F_HW_I2C {
 public:
  U8G2_SH1106_128X64_NONAME_F_HW_I2C(int rotation, uint8_t reset) { (void)rotation; (void)reset; }
  void setI2CAddress(uint8_t adr) { (void)adr; }
  bool begin() { return true; }
  void clearBuffer() {}
  void setFont(const uint8_t* font) { (void)font; }
  void drawStr(int x, int y, const char* s) { (void)x; (void)y; (void)s; }
  void sendBuffer() {}
};
