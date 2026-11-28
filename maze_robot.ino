// =============================================================================
//  maze_robot.ino - main entry point
//
//  Two independent navigation algorithms live in separate files:
//    NAV_ALGORITHM 1 -> maze_original.cpp  (V1, frozen original)
//    NAV_ALGORITHM 2 -> maze_smart.cpp     (V2, MPU + ultrasonic fingerprints + maze graph)
//  Select at compile time with NAV_ALGORITHM in sensor_config.h, or at run time over the
//  Serial Monitor: press 'x' (emergency stop), then '1' or '2' (the chosen algorithm restarts at once).
//  Only ONE algorithm is ever active; the selector halts the other.
// =============================================================================
#include "sensor_config.h"
#include "platform.h"
#include "motor_control.h"
#include "sensor_manager.h"
#include "sim_world.h"
#include "nav_selector.h"

void setup() {
  platformInit();
#if SIMULATION_MODE
  simInit(0);
  Serial.println(F("*** SIMULATION MODE - virtual maze, no hardware is driven ***"));
#endif
  navInit(NAV_ALGORITHM);
}

void loop() {
  navStep();
}
