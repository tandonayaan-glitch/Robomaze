# Maze-solving robot – two sketches

* **`V1.ino` – normal/original only:** greedy reactive solver. Ultrasonic only, open-loop timed turns. Contains nothing else.
* **`V2.ino` – everything:** the original V1 algorithm **and** the smart algorithm (MPU gyro heading + ultrasonic fingerprints + maze graph) plus the selector. Default is the smart one.

Each is **one self-contained sketch** (no other files needed). In `V2.ino` only one algorithm is active at a time; the other never touches the motors.
Each file has its own copy of the pin/threshold section ("section: sensor_config") – edit it in the file you use.
**All pins are dummy placeholders. Nothing has been run on a real robot** (see "What is and is not verified").

## Choosing the algorithm in V2.ino

* Compile time: `#define NAV_ALGORITHM 2` (smart, default) or `1` (original) in the sensor_config section.
* Run time (Serial Monitor 115200): send `x` (emergency stop), then `1` or `2`. A switch is refused while the robot is running.

## Use on the robot (Arduino IDE)

1. Open `V1.ino` **or** `V2.ino`. The IDE asks to move it into a folder of the same name – accept (IDE rule, not ours).
2. Edit the "sensor_config" section: real pins, `#define SIMULATION_MODE 0`, calibration values. V2 also has a "maze_smart_config" section.
3. V2 needs the `Wire` library (bundled) and ~1 KB RAM for the maze graph (`MAX_NODES`). Don't use a 2 KB-RAM board without lowering it.
4. First test with the wheels **off the ground**: check motor directions (`LEFT/RIGHT_MOTOR_REVERSED`), then `IMU_YAW_AXIS_SIGN` (V2: a right turn must read positive), then sensor readings.
5. Serial Monitor 115200: `x` = emergency stop, `r` = restart after a stop/error (V2.ino also `1`/`2`). Fit a **hardware** kill switch on the battery; the software e-stop is only polled.

Default is `SIMULATION_MODE 1` (virtual maze, no hardware driven) so the file runs safely before wiring exists.

## Repository layout

| Path | What |
|---|---|
| `V1.ino` | original algorithm only (generated) |
| `V2.ino` | original + smart + selector, everything (generated) |
| `README.md`, `COMPARISON.md` | this file; V1 vs V2 logic and simulation results |
| `dev/` | modular source (`maze_original.*`, `maze_smart.*`, `sensor_manager.*`, `motor_control.*`, `imu_mpu.*`, `heading_tracker.*`, `maze_memory.*`, `loop_detection.*`, simulator, selector) + PC tests |
| `dev/host_test/` | PC runner, unit tests, maze generator, V1 freeze checksums |

`V1.ino`/`V2.ino` are generated from `dev/` by `dev/host_test/make_single.py` (the modular files stay the source of truth). After editing anything in `dev/`, run it again. `dev/maze_robot.ino` + `nav_selector.*` is the multi-file form of the same two-in-one build that `V2.ino` now contains.

V1's navigation code is unchanged: `dev/maze_original.*` is checksum-frozen (`dev/host_test/v1_source.sha256`). Its text is used as-is in both sketches (in `V2.ino` it is wrapped in a `v1impl` namespace so its private names cannot clash with the smart code).

## Build and test on a PC (no robot needed)

Needs `g++` and `python3`.

```bash
cd dev/host_test
./build_single.sh                       # regenerates V1.ino/V2.ino, builds run_sim_v1 / run_sim_v2 from THOSE files
./run_sim_v2 --list                     # the 10 test mazes
./run_sim_v2 --maze 5 --algo 2 --explore --verbose   # V2.ino: smart algorithm on the multi-loop maze
./run_sim_v2 --maze 7 --algo 1          # V2.ino: its original algorithm
./run_sim_v1 --maze 7 --algo 1          # V1.ino (original only)
./build.sh && ./run_tests.sh            # V2 acceptance suite (modular build): 52 checks
g++ -std=c++11 -I. -I.. -o test_matching test_matching.cpp ../loop_detection.cpp ../maze_memory.cpp && ./test_matching
sha256sum -c v1_source.sha256           # proves V1 source is unchanged
```
`run_sim` options: `--maze N --algo 1|2 --explore --verbose --trace --seed S --no-noise --turn-err PCT --gyro-bias DPS --cap-ms MS`.
Rear sensor / left-hand variants: `EXTRA_FLAGS="-DREAR_SENSOR_INSTALLED=1 -DNAV_PREFER_LEFT=1" ./build.sh`, or edit the defines in the sketch.

## Test coverage (spec section 10 → test mazes)

| Required test | Maze | Where checked |
|---|---|---|
| simple corridor | 0 `corridor` | run_tests |
| T-junction | 1 `t_junction` | run_tests |
| four-way | 2 `four_way` | run_tests |
| dead end | 3 `dead_end_branch` (+ every maze) | run_tests |
| circular maze | 4 `circular_ring` (ring + inner stub, explore-only) | run_tests, closure + merge |
| several loops | 5/6 `multi_loop_*` (3×3 lattice, 4 loops) | run_tests |
| right-hand path returns to an earlier intersection | 7 `loop_back_to_junction` | run_tests |
| needs backtracking | 8 `backtracking_tree` (nested dead ends) | run_tests |
| same intersection approached from different directions | 5/6 (centre crossing from 4 sides), 7, and `test_matching` §2 | run_tests + unit |
| similar-looking but different intersections | 9 `similar_junctions`, and `test_matching` §4–5 | run_tests + unit |

Pass rules: goal mazes reach `G`; explore runs end `EXPLORATION COMPLETE` with node count equal to the ground-truth count, **0 false matches/merges, 0 duplicate nodes, 0 collisions**. Ground truth comes from the simulator through an observer hook; the algorithm never sees it.

## What you must provide later (hardware checklist)

* Board + available RAM/flash (sets `MAX_NODES`; V2 graph = 36 bytes/node).
* Motor driver model and wiring: per motor direction pin(s) + PWM pin, standby/enable pin if any; which wheel direction is "forward"; PWM range and the minimum PWM that moves the robot.
* Ultrasonic modules (model, trig/echo or single-wire?), pins, mounting height/position, beam spread, minimum range. Sensor position relative to the wheel axle (for `OPENING_*` tuning).
* Rear sensor present or not.
* MPU: exact chip (6050/6500/9250…), I2C address, axis orientation (which axis is vertical, sign), whether it is soft-mounted. V2 assumes MPU-6050-compatible registers.
* Emergency-stop button pin (or confirm none).
* Maze dimensions: corridor width, wall height, junction size (to set side wall/open thresholds, FP tolerances).
* Measured calibration: speed at BASE_SPEED_PCT in cm/s (V1 only), V1 `TURN_90_MS`, left/right motor trim, turn coast angle (`TURN_STOP_LEAD_DEG`).
* For V2: the real "goal" definition (V2 currently explores everything; goal detection is not implemented – the simulator stops at `G`).

## Temporary assumptions (replace when hardware is known)

* Generic dual H-bridge: two direction pins + one PWM pin per motor (`motor_control.cpp`).
* HC-SR04-style trig/echo ultrasonic modules, speed of sound 343 m/s (`sensor_manager.cpp`).
* MPU-6050-compatible gyro on I2C 0x68, ±250 °/s range, Z axis vertical (`imu_mpu.cpp`).
* Orthogonal maze (corridors meet at ~90°): V2 snaps heading to multiples of 90°.
* Example thresholds in `sensor_config.h` match the 20 cm corridor of the simulator, not a real maze.

## What is and is not verified

Verified (on a PC, with the real navigation code against the simulator, including the generated `V1.ino`/`V2.ino` themselves: V1.ino and V2.ino-with-algorithm-1 both reproduce the frozen V1 log hash; V2.ino-with-algorithm-2 gives results identical to the modular build on all 10 mazes and 2 seeds): all tests above, repeated over several noise seeds and with a +10 % turn-rate error and 2.5 °/s gyro bias; V1 unchanged (log hash + source checksum); the hardware code path (`SIMULATION_MODE 0`) **compiles** for both algorithms with a stub Arduino API.

**Not verified:** anything on real hardware; compilation with the actual Arduino/board toolchain; the real MPU/ultrasonic/motor behaviour. The simulator is simple: kinematic steering, a round collision body, no ultrasonic beam cone/reflections/crosstalk, simple gyro noise + bias walk. Expect to re-tune thresholds, `OPENING_MIN_TIME_MS`, turn speeds and tolerances on the real robot, and re-run the tests with the simulator parameters (`SimParams` in `sim_world.h`) adjusted to what you measure.

## Known limits of V2 (read before trusting it)

* No encoders → no distances. Location recognition is topological: two *different* places that look identical **and** have identical surroundings for several steps can still be confused (periodic mazes). Single strong matches are never merged on their own; merges need a known edge, or `CONFIRM_STEPS` consistent nodes, or loop recovery forcing a decision (`loopRecovery`, logged) – the one place a wrong merge is still possible.
* Heading drift is bounded by bias calibration, zero-rate updates at every stop, and snapping to 90°. An accelerometer cannot observe yaw and no magnetometer is assumed, so no sensor fusion is used for heading. If the real maze is not orthogonal, snapping must be changed.
* Side openings are detected by *duration* (`OPENING_MIN_TIME_MS`), not distance; it must be re-tuned if the cruise speed changes.
