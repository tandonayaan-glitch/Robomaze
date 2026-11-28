# Maze-solving robot – two independent navigation algorithms

* **V1 – ORIGINAL** (`maze_original.*`): greedy reactive solver. Ultrasonic only, open-loop timed turns. **Frozen** – unchanged.
* **V2 – SMART** (`maze_smart.*`): MPU heading + ultrasonic fingerprints + a graph of the maze. Recognises places it has been, detects loops, backtracks.

Both share one hardware layer (pins, sensors, motors). Only one algorithm is ever active.
**All pins are dummy placeholders. Nothing has been run on a real robot** (see "What is and is not verified").

## Files

| File | Purpose | Used by |
|---|---|---|
| `maze_robot.ino` | entry point (`setup`/`loop`) | – |
| `nav_selector.*` | chooses V1 or V2, switches safely | – |
| `sensor_config.h` | **all pins + thresholds + build switches** | both |
| `sensor_manager.*` | ultrasonic read, validation, median filter, wall/open + hysteresis, wall centring | both |
| `motor_control.*` | motor driver layer, emergency stop | both |
| `platform.*` | time, `delayMs()`, serial commands (`x`,`r`,`1`,`2`) | both |
| `sim_world.*`, `sim_mazes.h` | virtual maze, ultrasonic + gyro simulation | both (simulation only) |
| `maze_original.*` | **V1** | V1 |
| `imu_mpu.*` | MPU driver (only file that talks to the IMU) | V2 |
| `heading_tracker.*` | gyro calibration, heading, drift handling, closed-loop turns | V2 |
| `maze_memory.*` | graph: nodes, exits, fingerprints, merge, backtrack search | V2 |
| `loop_detection.*` | fingerprint similarity (rotation aware), arrival identification, route history | V2 |
| `maze_smart.*`, `maze_smart_config.h` | **V2** state machine + its tuning | V2 |
| `host_test/` | PC build: runner, unit tests, maze generator, V1 freeze checksums | – |

V1 and V2 do not call each other and do not share navigation state. V1 does not include the IMU, memory or matching files.

## Switching between V1 and V2

* **Compile time:** in `sensor_config.h` set `#define NAV_ALGORITHM 1` (original) or `2` (smart). Default is 1.
* **Run time (Serial Monitor, 115200):** `x` = emergency stop, then `1` or `2` selects the algorithm and restarts it. A switch is refused while the robot is running – stop it first. `r` restarts the current algorithm after a stop/error.
* Other switches in `sensor_config.h`: `SIMULATION_MODE` (1 = virtual maze, 0 = hardware), `REAR_SENSOR_INSTALLED`, `NAV_PREFER_LEFT` (0 = right-hand default).

## Build and test on a PC (no robot needed)

Needs `g++` and `python3`.

```bash
cd host_test
./build.sh                       # builds run_sim (+ regenerates the test mazes)
./run_sim --list                 # the 10 test mazes
./run_sim --maze 5 --algo 2 --explore --verbose   # watch V2 explore the multi-loop maze
./run_sim --maze 7 --algo 1      # watch V1 on the same kind of maze
./run_tests.sh                   # V2 acceptance suite: 52 checks, noise seeds, harsh gyro/turn errors
g++ -std=c++11 -I. -I.. -o test_matching test_matching.cpp ../loop_detection.cpp ../maze_memory.cpp && ./test_matching
sha256sum -c v1_source.sha256    # proves V1 source is unchanged
```
`run_sim` options: `--maze N --algo 1|2 --explore --verbose --trace --seed S --no-noise --turn-err PCT --gyro-bias DPS --cap-ms MS`.
Rear sensor / left-hand variants: `EXTRA_FLAGS="-DREAR_SENSOR_INSTALLED=1 -DNAV_PREFER_LEFT=1" ./build.sh`.

## Build for the robot (Arduino IDE)

1. Put the whole `maze_robot/` folder (folder name must match `maze_robot.ino`) in your sketchbook. `host_test/` is ignored by the IDE.
2. Edit `sensor_config.h`: real pins, `SIMULATION_MODE 0`, calibration values. For V2 also review `maze_smart_config.h`.
3. V2 needs the board's `Wire` library (included with Arduino) and about 1 KB RAM for the maze graph (`MAX_NODES`). Do not use a board with 2 KB RAM unless you lower `MAX_NODES`.
4. First tests with the wheels **off the ground**: check motor directions, `LEFT/RIGHT_MOTOR_REVERSED`, `IMU_YAW_AXIS_SIGN` (right turn must read positive in V2's `GYRO CAL`/`TURN RECORD` output), then sensor readings.
5. Keep a **hardware** kill switch on the battery. The software emergency stop (button pin / `x`) is polled in software.

SIMULATION_MODE on a real board works too (virtual maze), but the maze tables are sized for a PC; on a 2 KB board only use the first few mazes.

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

Verified (on a PC, with the real navigation code against the simulator): all tests above, repeated over several noise seeds and with a +10 % turn-rate error and 2.5 °/s gyro bias; V1 unchanged (log hash + source checksum); the hardware code path (`SIMULATION_MODE 0`) **compiles** for both algorithms with a stub Arduino API.

**Not verified:** anything on real hardware; compilation with the actual Arduino/board toolchain; the real MPU/ultrasonic/motor behaviour. The simulator is simple: kinematic steering, a round collision body, no ultrasonic beam cone/reflections/crosstalk, simple gyro noise + bias walk. Expect to re-tune thresholds, `OPENING_MIN_TIME_MS`, turn speeds and tolerances on the real robot, and re-run the tests with the simulator parameters (`SimParams` in `sim_world.h`) adjusted to what you measure.

## Known limits of V2 (read before trusting it)

* No encoders → no distances. Location recognition is topological: two *different* places that look identical **and** have identical surroundings for several steps can still be confused (periodic mazes). Single strong matches are never merged on their own; merges need a known edge, or `CONFIRM_STEPS` consistent nodes, or loop recovery forcing a decision (`loopRecovery`, logged) – the one place a wrong merge is still possible.
* Heading drift is bounded by bias calibration, zero-rate updates at every stop, and snapping to 90°. An accelerometer cannot observe yaw and no magnetometer is assumed, so no sensor fusion is used for heading. If the real maze is not orthogonal, snapping must be changed.
* Side openings are detected by *duration* (`OPENING_MIN_TIME_MS`), not distance; it must be re-tuned if the cruise speed changes.
