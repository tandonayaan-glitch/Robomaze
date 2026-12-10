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
#endif

static const uint8_t  COLS   = 128;
static const uint8_t  ROWS   = DISPLAY_HEIGHT / 8;   // text rows (8 px each)
static const uint8_t  CHARS  = 21;                   // 6 px per character cell (5 px glyph + 1 gap)
static const uint8_t  PAGES  = 5;
static const uint32_t PAGE_MS = 3000;                // time per page
static const uint32_t REFRESH_MS = 300;              // redraw the live values this often

static uint8_t fb[COLS * (DISPLAY_HEIGHT / 8)];      // page-major: index = (y / 8) * COLS + x

static bool    mpuPresent = false, apdsPresent = false;
static uint8_t mpuWho = 0, apdsId = 0;
static bool    hardwareOk = false;                   // OLED answered the init sequence
static uint8_t page = 0;
static uint32_t pageSince = 0, lastDraw = 0;
static bool    dirty = true;
static char    logLines[3][CHARS + 1];               // newest last
static uint8_t logCount = 0;

// ============================================================ frame buffer and text
static void setPixel(uint8_t x, uint8_t y) {
  if (x >= COLS || y >= DISPLAY_HEIGHT) return;
  fb[(y >> 3) * COLS + x] |= (uint8_t)(1u << (y & 7));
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
  if (row >= ROWS) return;
  memset(&fb[row * COLS], 0, COLS);
  for (uint8_t i = 0; i < CHARS && s[i]; i++) drawChar(row, i, s[i]);
}

// ============================================================ pages (text only, layout-testable)
static void renderPage(char lines[][CHARS + 1]) {
  char b[CHARS + 1];
  for (uint8_t r = 0; r < ROWS; r++) lines[r][0] = 0;
  if (page == 0) {                                       // SONAR
    snprintf(lines[0], CHARS + 1, "SONAR (cm)");
    static const char* names[3] = { "F", "L", "R" };
    static const Dir dirs[3]    = { DIR_FRONT, DIR_LEFT, DIR_RIGHT };
    const WallView& v = sensorsView();
    for (uint8_t k = 0; k < 3; k++) {
      Dir d = dirs[k];
      const char* st = v.state[d] == WS_WALL ? "WALL" : (v.state[d] == WS_OPEN ? "OPEN" : "----");
      if (v.distValid[d]) snprintf(b, sizeof b, "%s %6.1f %s", names[k], (double)v.dist[d], st);
      else                snprintf(b, sizeof b, "%s     -- %s", names[k], st);
      snprintf(lines[k + 1], CHARS + 1, "%s", b);
    }
  } else if (page == 1) {                                // IMU
    snprintf(lines[0], CHARS + 1, "MPU6050 0x68");
    if (mpuPresent) snprintf(lines[1], CHARS + 1, "MPU OK  WHO %02X", (unsigned)mpuWho);
    else            snprintf(lines[1], CHARS + 1, "MPU NOT FOUND");
    snprintf(lines[2], CHARS + 1, "hdg %.1f bias %.2f", (double)headingDeg(), (double)headingBiasDps());
    snprintf(lines[3], CHARS + 1, "confident %s", headingConfident() ? "YES" : "NO");
  } else if (page == 2) {                                // APDS
    snprintf(lines[0], CHARS + 1, "APDS-9960 0x39");
    snprintf(lines[1], CHARS + 1, apdsPresent ? "present" : "NOT FOUND");
    if (apdsPresent) snprintf(lines[2], CHARS + 1, "ID 0x%02X %s", (unsigned)apdsId, apdsId == 0xAB ? "OK" : "WRONG");
    else             snprintf(lines[2], CHARS + 1, "ID not read");
    snprintf(lines[3], CHARS + 1, "colour not used yet");
  } else if (page == 3) {                                // NAV
    uint8_t algo = navActive();
    snprintf(lines[0], CHARS + 1, "NAV");
    snprintf(lines[1], CHARS + 1, "algo %d %s", (int)algo, algo == 2 ? "smart" : "original");
    snprintf(lines[2], CHARS + 1, "state %s", navStateName());
    snprintf(lines[3], CHARS + 1, "nodes %d %s", (int)memRootCount(), navOutcome());
  } else {                                               // LOG
    snprintf(lines[0], CHARS + 1, "LOG (newest last)");
    // newest line at the bottom; fewer than 3 lines leave the top rows empty
    for (uint8_t i = 0; i < logCount; i++)
      snprintf(lines[1 + (3 - logCount) + i], CHARS + 1, "%s", logLines[i]);
  }
}

static void drawPage() {
  char lines[8][CHARS + 1];
  renderPage(lines);
  for (uint8_t r = 0; r < ROWS; r++) drawLine(r, lines[r]);
}

// ============================================================ OLED I2C (hardware only)
#if !SIMULATION_MODE
static const uint8_t OLED_CONTROL_CMD  = 0x00;
static const uint8_t OLED_CONTROL_DATA = 0x40;
static const uint8_t OLED_COL_OFFSET   = DISPLAY_SH1106 ? 2 : 0;   // SH1106 has 132 columns, the image starts at 2

static bool oledCmd(uint8_t c) {
  Wire.beginTransmission(DISPLAY_I2C_ADDRESS); Wire.write(OLED_CONTROL_CMD); Wire.write(c);
  return Wire.endTransmission() == 0;
}
static bool oledInitChip() {
  static const uint8_t init[] = {
    0xAE,                                   // display off
    0xD5, 0x80,                             // clock divide
    0xA8, (uint8_t)(DISPLAY_HEIGHT - 1),    // multiplex ratio
    0xD3, 0x00,                             // display offset
    0x40,                                   // start line 0
    0x8D, 0x14,                             // charge pump on (SSD1306)
    0xA1, 0xC8,                             // segment / COM scan direction
    0xDA, (uint8_t)(DISPLAY_HEIGHT == 64 ? 0x12 : 0x02),   // COM pins
    0x81, 0xCF,                             // contrast
    0xD9, 0xF1,                             // pre-charge
    0xDB, 0x40,                             // VCOMH
    0xA4, 0xA6,                             // follow RAM, normal (not inverted)
    0xAF                                    // display on
  };
  for (uint8_t i = 0; i < sizeof init; i++) if (!oledCmd(init[i])) return false;
  return true;
}
static void oledPush() {
  for (uint8_t p = 0; p < ROWS; p++) {
    oledCmd((uint8_t)(0xB0 | p));                                   // page address
    oledCmd((uint8_t)(0x00 | (OLED_COL_OFFSET & 0x0F)));            // column low
    oledCmd((uint8_t)(0x10 | (OLED_COL_OFFSET >> 4)));              // column high
    for (uint8_t x = 0; x < COLS; x += 16) {
      Wire.beginTransmission(DISPLAY_I2C_ADDRESS); Wire.write(OLED_CONTROL_DATA);
      for (uint8_t i = 0; i < 16; i++) Wire.write(fb[p * COLS + x + i]);
      Wire.endTransmission();
    }
  }
}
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
  mpuPresent  = i2cRead1(IMU_I2C_ADDRESS, 0x75, &mpuWho);            // WHO_AM_I
  apdsPresent = i2cHas(APDS9960_I2C_ADDRESS);
  if (apdsPresent) i2cRead1(APDS9960_I2C_ADDRESS, 0x92, &apdsId);     // APDS ID register
  hardwareOk = oledInitChip();
#endif
  memset(fb, 0, sizeof fb);
  logCount = 0;
  pageSince = lastDraw = nowMs();
  dirty = true;
}

void displayService() {
  uint32_t now = nowMs();
  if (now - pageSince >= PAGE_MS) { page = (uint8_t)((page + 1) % PAGES); pageSince = now; dirty = true; }
  if (now - lastDraw >= REFRESH_MS) dirty = true;
  if (!dirty) return;
  dirty = false; lastDraw = now;
  drawPage();
#if !SIMULATION_MODE
  if (hardwareOk) oledPush();
#endif
}

void displayPushLog(const char* text) {
  if (logCount < 3) {
    snprintf(logLines[logCount], CHARS + 1, "%s", text);
    logCount++;
  } else {
    memmove(logLines[0], logLines[1], sizeof logLines[0] * 2);
    snprintf(logLines[2], CHARS + 1, "%s", text);
  }
  if (page == 4) dirty = true;
}
