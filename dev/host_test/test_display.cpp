// Layout check for the OLED status pages (PC only): runs the simulated robot for a few seconds,
// draws every page into the display frame buffer and prints it as text.
// build + run: see the command used in the commit notes, or ./build_display_test.sh
#include "../display.cpp"                 // the .cpp itself, so its static frame buffer and page code are visible
#include "../sim_world.h"
#include "../nav_selector.h"
#include "../data_log.h"

SerialShim Serial;
unsigned long millis() { return nowMs(); }
unsigned long micros() { return nowUs(); }

static void showFrame() {
  for (uint8_t r = 0; r < DISPLAY_HEIGHT / 8; r++) {
    for (uint8_t y = 0; y < 8; y++) {
      for (uint8_t x = 0; x < DSP_COLS; x++) putchar((fb[r * DSP_COLS + x] >> y) & 1 ? '#' : '.');
      putchar('\n');
    }
  }
}

int main() {
  simInit(7, 1);
  platformInit();                         // opens robot_log.txt (PC) as on the robot
  navInit(2);                             // also starts the display and connects the log hook
  while (nowMs() < 4000) navStep();       // a few seconds of simulated driving: fills sensors, map, log
  for (uint8_t p = 0; p < DSP_PAGES; p++) {
    page = p; dirty = true;
    drawPage();
    printf("--- page %d ---\n", p);
    showFrame();
  }
  return 0;
}
