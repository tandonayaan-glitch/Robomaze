#!/bin/bash
# Compiles the generated single-file sketches and builds PC runners that execute them: run_sim_v1, run_sim_v2.
set -e
cd "$(dirname "$0")"
python3 make_single.py > /dev/null
F="-std=c++11 -O1 -Wall -Wextra -Wno-unused-variable -Wno-unused-function -Wno-unused-parameter -DHOST_BUILD=1 -I. -I.."
# V2 runner links the real V2.ino. V1 runner links V1.ino; run_sim's V2-only calls are satisfied by the modular maze_memory/maze_smart objects that are never run.
g++ $F -DSIMULATION_MODE=1 -o run_sim_v2 run_sim.cpp -x c++ ../../V2.ino     # V2.ino contains both algorithms + selector: no shim needed
g++ $F -DSIMULATION_MODE=1 -DSINGLE_V1 -c -o /tmp/v1_ino.o -x c++ ../../V1.ino
g++ $F -DSIMULATION_MODE=1 -DSINGLE_V1 -o run_sim_v1 run_sim.cpp single_shim.cpp /tmp/v1_ino.o ../maze_memory.cpp ../maze_smart.cpp ../heading_tracker.cpp ../loop_detection.cpp ../imu_mpu.cpp 2>&1 | head -20
echo "single-file build ok"
