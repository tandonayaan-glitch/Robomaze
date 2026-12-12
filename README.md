# Maze-solving robot – two sketches

* **`V1.ino` – normal/original only:** greedy reactive solver. Ultrasonic only, open-loop timed turns. Contains nothing else.
* **`V2.ino` – everything:** the original V1 algorithm **and** the smart algorithm (MPU gyro heading + ultrasonic fingerprints + maze graph) plus the selector. Default is the smart one.

Each is **one self-contained sketch** (no other files needed). In `V2.ino` only one algorithm is active at a time; the other never touches the motors.
Each file has its own copy of the pin/threshold section ("section: sensor_config") – edit it in the file you use.
**Pins follow the Rescue Bot wiring list** (ESP32 + two L298N, three HC-SR04, MPU and APDS-9960; see `dev/sensor_config.h`). **Nothing has been run on a real robot** (see "What is and is not verified"). Not yet wired: the e-stop button (placeholder pin), the rear sensor, and ENA/ENB, so the motors run at full speed only.

## Choosing the algorithm in V2.ino

* Compile time: `#define NAV_ALGORITHM 2` (smart, default) or `1` (original) in the sensor_config section.
* Run time (Serial Monitor 115200): send `x` (emergency stop), then `1` or `2`. A switch is refused while the robot is running.

## OLED status screen (V2)

`dev/display.cpp` drives a 1.3" 128×64 monochrome OLED (SH1106 controller, I2C address 0x3C, silkscreen `RGL 1.3" v2.2`). It is wired to ESP32 GPIO 16 (SDA) and GPIO 17 (SCL), on the same bus as the MPU and APDS-9960. VCC goes to the 5 V (VIN) pin; the board's own regulator makes 3.3 V for the logic.

It needs the **U8g2** library: in the Arduino IDE, open Tools > Manage Libraries, search "U8g2", and install it. The screen uses `U8G2_SH1106_128X64_NONAME_F_HW_I2C`. Using an SSD1306 driver on this panel shifts the picture by 2 pixels.

It cycles through five pages every 3 s:

| Page | Shows |
|---|---|
| SONAR | front, left, right distance in cm and WALL/OPEN state |
| IMU | MPU found and WHO_AM_I, heading, gyro bias, whether heading is confident |
| APDS | APDS-9960 found and its ID register (expects 0xAB) |
| NAV | algorithm, current state, map size and outcome |
| LOG | the newest log lines (the same text the flash log records) |

Settings are in `dev/display.h`: `DISPLAY_HEIGHT` (64 for this panel) and `DISPLAY_I2C_ADDRESS` (0x3C). The screen shows four lines at once, so it cannot show every log line; the flash log holds all of them.

Layout check on the PC: `dev/host_test/build_display_test.sh` prints each page as text. The OLED has not been run on the robot yet.

## Hardware check (run this first)

`dev/hardware_test/hardware_test.ino` is a standalone sketch that checks each part of the wiring with the real pins, without the navigation code. Open it in the Arduino IDE and run it on the ESP32:

1. I2C: the MPU (0x68) and APDS-9960 (0x39) answer; the MPU identifies as a known chip; the APDS-9960 ID is 0xAB.
2. Gyro: reads near 0 dps while still.
3. Ultrasonics: each sensor returns valid distances (hold an object 10–40 cm away).
4. Motors: **lift the robot so the wheels are off the ground first.** Each channel and each side runs forward then reverse for 1 s. Send `x` to stop.

Then it prints live distances. The sketch does not run the maze. Results print as PASS/FAIL in the Serial Monitor at 115200.

## Use on the robot (Arduino IDE)

1. Open `V1.ino` **or** `V2.ino`. The IDE asks to move it into a folder of the same name – accept (IDE rule, not ours).
2. Edit the "sensor_config" section: real pins, `#define SIMULATION_MODE 0`, calibration values. V2 also has a "maze_smart_config" section.
3. V2 needs the `Wire` library (bundled) and ~1 KB RAM for the maze graph (`MAX_NODES`). Don't use a 2 KB-RAM board without lowering it.
4. First test with the wheels **off the ground**: check motor directions (`LEFT/RIGHT_MOTOR_REVERSED`), then `IMU_YAW_AXIS_SIGN` (V2: a right turn must read positive), then sensor readings.
5. Serial Monitor 115200: `x` = emergency stop, `r` = restart after a stop/error (V2.ino also `1`/`2`), `l` = dump the flash log, `K` = erase the flash log (`l` and `K` only while stopped). Fit a **hardware** kill switch on the battery; the software e-stop is only polled.

## Data log (everything the robot does, saved on the ESP32)

Every run writes a text file, `/robot_log.txt`, to the ESP32's on-board flash (LittleFS). The file is kept across reboots until you erase it with `K`. The same logger runs on the PC simulator, where it writes `robot_log.txt` in the current folder.

Each line is `<milliseconds since boot> <TAG> <text>`:

| Tag | When | Example |
|---|---|---|
| `BOOT` | every start | `0 BOOT log start sim=0 nav=2 gyro_every_n=10 budget_bytes=...` |
| `NAV` | algorithm started or switched | `0 NAV start algorithm=2` |
| `MOTOR` | every change of commanded speed, for both motors (`L` left, `R` right, -100..100) | `1234 MOTOR L=45.0 R=-45.0` (a turn shows up as opposite signs) |
| `ESTOP` | e-stop latched or cleared (once per press) | `5000 ESTOP latched` |
| `SENS` | every ultrasonic sweep: raw cm per sensor (F, L, R, B; `-1` = no valid echo, `-9` = not installed) and state per sensor (`W` wall, `O` open, `U` unknown) | `812 SENS F=23.4 L=9.8 R=31.0 B=-9.0 st=UWOU` |
| `GYRO` | gyro samples, every `LOG_GYRO_EVERY_N`th (default 10): raw deg/s and integrated heading | `830 GYRO raw=0.42 hdg=37.10` |
| `GYRO_CAL`, `ZUPT`, `SNAP` | gyro calibration, zero-rate update, heading snap to 90° | |
| `TURN_START`, `TURN_END` | every closed-loop turn (V2): target, angle actually turned, class (0 other, 1 about 90°, 2 about 180°), ok flag | |
| `DECIDE`, `EVENT`, `RECOVERY` | V2 decisions, node/match/merge events, loop recovery | |
| `ERROR` | any error stop | |

V1's source is checksum-frozen, so V1 does not log its own decisions. Its motor and sensor lines still record everything it does.

**Storage.** Measured on the simulator, a run uses about 2.6 KB per second. The data partition depends on the Arduino partition scheme you pick (Tools > Partition Scheme). Roughly: the default 4 MB scheme gives about 1.3 MB, so about 8 minutes of run. Set `LOG_GYRO_EVERY_N` lower (down to 1) for more gyro detail, at the cost of run length. The log stops at the reserved limit and writes one `LOG FULL` line. If you need hours, use a bigger data partition, or an SD card (not implemented).

**Getting the file back.** Pick one:

1. **Script (recommended).** Needs Python 3 and pyserial (`pip install pyserial`). Close the Arduino Serial Monitor first, since only one program can hold the port:

   ```bash
   cd dev/host_test
   python3 extract_log.py /dev/ttyUSB0 my_run1.txt
   ```

   On Windows use the COM port, e.g. `python extract_log.py COM5 my_run1.txt`. The script sends `x` (stop) and then `l` (dump), and saves the text between the markers. You can also re-parse a saved Serial capture with `python3 extract_log.py --from-capture saved.txt my_run1.txt`.
2. **Serial Monitor by hand.** Send `x`, then `l`. The text appears between `=== LOG DUMP BEGIN ===` and `=== LOG DUMP END ===`. Copy it into a file. This is slow for long logs.
3. **Raw flash read** (no firmware needed, works even if the sketch is broken). Find the LittleFS partition offset and size in your partition table, then:

   ```bash
   esptool.py --port /dev/ttyUSB0 read_flash <offset> <size> flash_fs.bin
   ```

   The result is a LittleFS image, which the `littlefs-python` tool (or `mklittlefs` in the ESP32 tool chain) can unpack. Offsets depend on the partition scheme, so read them from the partition table first.

Erasing: send `K` (only while stopped). It deletes the file and starts a new one.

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
* Motor driver: ENA/ENB (PWM) pins for both L298N boards, or confirm the enable jumpers stay on (full speed only). Which wheel direction is "forward"; PWM range and the minimum PWM that moves the robot.
* Ultrasonic modules (model, trig/echo or single-wire?), pins, mounting height/position, beam spread, minimum range. Sensor position relative to the wheel axle (for `OPENING_*` tuning).
* Rear sensor present or not.
* MPU: exact chip (6050/6500/9250…), I2C address, axis orientation (which axis is vertical, sign), whether it is soft-mounted. V2 assumes MPU-6050-compatible registers.
* Emergency-stop button pin (or confirm none).
* Maze dimensions: corridor width, wall height, junction size (to set side wall/open thresholds, FP tolerances).
* Measured calibration: speed at BASE_SPEED_PCT in cm/s (V1 only), V1 `TURN_90_MS`, left/right motor trim, turn coast angle (`TURN_STOP_LEAD_DEG`).
* For V2: the real "goal" definition (V2 currently explores everything; goal detection is not implemented – the simulator stops at `G`).

## Temporary assumptions (replace when hardware is known)

* Two L298N boards, one per side. Each side drives two channels (IN1/IN2 and IN3/IN4) in parallel. No ENA/ENB pins yet, so speed control is off (`motor_control.cpp`, `LEFT_/RIGHT_MOTOR_CHANNELS`).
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
