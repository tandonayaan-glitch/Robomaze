#include "display.h"
#include "display_font.h"
#include "platform.h"
#include "sensor_manager.h"
#include "heading_tracker.h"
#include "nav_selector.h"
#include "maze_memory.h"
#include <string.h>
#include <stdio.h>
#if !SIMULATION_MODE
#include <Wire.h>
#include <U8g2lib.h>                       // install "U8g2" in the Arduino Library Manager
// 1.3" 128x64 SH1106. U8g2 handles the SH1106 column offset; the address is 7-bit 0x3C (U8g2 wants 0x78).
static U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#endif

static const uint8_t  DSP_COLS   = 128;
static const uint8_t  DSP_ROWS   = DISPLAY_HEIGHT / 8;   // text rows (8 px each)
static const uint8_t  DSP_CHARS  = 21;                   // 6 px per character cell (5 px glyph + 1 gap)
static const uint8_t  DSP_PAGES  = 5;
static const uint32_t PAGE_MS = 3000;                // time per page
static const uint32_t REFRESH_MS = 300;              // redraw the live values this often

static uint8_t fb[DSP_COLS * (DISPLAY_HEIGHT / 8)];      // page-major: index = (y / 8) * DSP_COLS + x

static bool    mpuPresent = false, apdsPresent = false;
static uint8_t mpuWho = 0, apdsId = 0;
static bool    hardwareOk = false;                   // OLED answered the init sequence
static uint8_t page = 0;
static uint32_t pageSince = 0, lastDraw = 0;
static bool    dirty = true;
static char    logLines[3][DSP_CHARS + 1];               // newest last
static uint8_t logCount = 0;

// ============================================================ frame buffer and text
static void setPixel(uint8_t x, uint8_t y) {
  if (x >= DSP_COLS || y >= DISPLAY_HEIGHT) return;
  fb[(y >> 3) * DSP_COLS + x] |= (uint8_t)(1u << (y & 7));
}
static void drawChar(uint8_t row, uint8_t col, char c) {
  if (c < 32 || c > 126) c = '?';
  const uint8_t* g = FONT5X7[c - 32];
  uint8_t x0 = col * 6, y0 = row * 8;
  for (uint8_t x = 0; x < 5; x++)
    for (uint8_t y = 0; y < 7; y++)
      if (g[x] & (1u << y)) setPixel(x0 + x, y0 + y);
}
static void drawLine(uint8_t row, const char* s) {
  if (row >= DSP_ROWS) return;
  memset(&fb[row * DSP_COLS], 0, DSP_COLS);
  for (uint8_t i = 0; i < DSP_CHARS && s[i]; i++) drawChar(row, i, s[i]);
}

// ============================================================ pages (text only, layout-testable)
static void renderPage(char lines[][DSP_CHARS + 1]) {
  char b[DSP_CHARS + 1];
  for (uint8_t r = 0; r < DSP_ROWS; r++) lines[r][0] = 0;
  if (page == 0) {                                       // SONAR
    snprintf(lines[0], DSP_CHARS + 1, "SONAR (cm)");
    static const char* names[3] = { "F", "L", "R" };
    static const Dir dirs[3]    = { DIR_FRONT, DIR_LEFT, DIR_RIGHT };
    const WallView& v = sensorsView();
    for (uint8_t k = 0; k < 3; k++) {
      Dir d = dirs[k];
      const char* st = v.state[d] == WS_WALL ? "WALL" : (v.state[d] == WS_OPEN ? "OPEN" : "----");
      if (v.distValid[d]) snprintf(b, sizeof b, "%s %6.1f %s", names[k], (double)v.dist[d], st);
      else                snprintf(b, sizeof b, "%s     -- %s", names[k], st);
      snprintf(lines[k + 1], DSP_CHARS + 1, "%s", b);
    }
  } else if (page == 1) {                                // IMU
    snprintf(lines[0], DSP_CHARS + 1, "MPU6050 0x68");
    if (mpuPresent) snprintf(lines[1], DSP_CHARS + 1, "MPU OK  WHO %02X", (unsigned)mpuWho);
    else            snprintf(lines[1], DSP_CHARS + 1, "MPU NOT FOUND");
    snprintf(lines[2], DSP_CHARS + 1, "hdg %.1f bias %.2f", (double)headingDeg(), (double)headingBiasDps());
    snprintf(lines[3], DSP_CHARS + 1, "confident %s", headingConfident() ? "YES" : "NO");
  } else if (page == 2) {                                // APDS
    snprintf(lines[0], DSP_CHARS + 1, "APDS-9960 0x39");
    snprintf(lines[1], DSP_CHARS + 1, apdsPresent ? "present" : "NOT FOUND");
    if (apdsPresent) snprintf(lines[2], DSP_CHARS + 1, "ID 0x%02X %s", (unsigned)apdsId, apdsId == 0xAB ? "OK" : "WRONG");
    else             snprintf(lines[2], DSP_CHARS + 1, "ID not read");
    snprintf(lines[3], DSP_CHARS + 1, "colour not used yet");
  } else if (page == 3) {                                // NAV
    uint8_t algo = navActive();
    snprintf(lines[0], DSP_CHARS + 1, "NAV");
    snprintf(lines[1], DSP_CHARS + 1, "algo %d %s", (int)algo, algo == 2 ? "smart" : "original");
    snprintf(lines[2], DSP_CHARS + 1, "state %s", navStateName());
    snprintf(lines[3], DSP_CHARS + 1, "nodes %d %s", (int)memRootCount(), navOutcome());
  } else {                                               // LOG
    snprintf(lines[0], DSP_CHARS + 1, "LOG (newest last)");
    // newest line at the bottom; fewer than 3 lines leave the top rows empty
    for (uint8_t i = 0; i < logCount; i++)
      snprintf(lines[1 + (3 - logCount) + i], DSP_CHARS + 1, "%s", logLines[i]);
  }
}

static void drawPage() {
  char lines[8][DSP_CHARS + 1];
  renderPage(lines);
#if SIMULATION_MODE
  for (uint8_t r = 0; r < DSP_ROWS; r++) drawLine(r, lines[r]);      // PC layout test reads the frame buffer
#else
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);                                // 6x10 font: 21 characters per line
  for (uint8_t r = 0; r < 4 && r < 8; r++) u8g2.drawStr(0, 12 + r * 14, lines[r]);   // 4 lines, 14 px apart
  u8g2.sendBuffer();
#endif
}

// ============================================================ OLED I2C (hardware only, via U8g2)
#if !SIMULATION_MODE
static bool i2cHas(uint8_t addr) { Wire.beginTransmission(addr); return Wire.endTransmission() == 0; }
static bool i2cRead1(uint8_t addr, uint8_t reg, uint8_t* out) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 1) != 1) return false;
  *out = Wire.read();
  return true;
}
#endif

// ============================================================ public API
void displayInit() {
#if !SIMULATION_MODE
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  mpuPresent  = i2cRead1(IMU_I2C_ADDRESS, 0x75, &mpuWho);             // WHO_AM_I
  apdsPresent = i2cHas(APDS9960_I2C_ADDRESS);
  if (apdsPresent) i2cRead1(APDS9960_I2C_ADDRESS, 0x92, &apdsId);      // APDS ID register
  u8g2.setI2CAddress((uint8_t)(DISPLAY_I2C_ADDRESS << 1));             // U8g2 takes the 8-bit address
  u8g2.begin();
  hardwareOk = i2cHas(DISPLAY_I2C_ADDRESS);
#endif
  memset(fb, 0, sizeof fb);
  logCount = 0;
  pageSince = lastDraw = nowMs();
  dirty = true;
}

void displayService() {
  uint32_t now = nowMs();
  if (now - pageSince >= PAGE_MS) { page = (uint8_t)((page + 1) % DSP_PAGES); pageSince = now; dirty = true; }
  if (now - lastDraw >= REFRESH_MS) dirty = true;
  if (!dirty) return;
  dirty = false; lastDraw = now;
#if !SIMULATION_MODE
  if (!hardwareOk) return;
#endif
  drawPage();
}

void displayPushLog(const char* text) {
  if (logCount < 3) {
    snprintf(logLines[logCount], DSP_CHARS + 1, "%s", text);
    logCount++;
  } else {
    memmove(logLines[0], logLines[1], sizeof logLines[0] * 2);
    snprintf(logLines[2], DSP_CHARS + 1, "%s", text);
  }
  if (page == 4) dirty = true;
}
