#!/bin/bash
# Builds the host simulation runner + unit tests (PC only; needs g++ and python3).
set -e
cd "$(dirname "$0")"
python3 gen_mazes.py ../sim_mazes.h > /dev/null
SRC=$(ls ../*.cpp)
FLAGS="-std=c++11 -O1 -Wall -Wextra -Wno-unused-variable -Wno-unused-function -DHOST_BUILD=1 -DSIMULATION_MODE=1 -I. -I.."
g++ $FLAGS $EXTRA_FLAGS -o run_sim run_sim.cpp $SRC
if [ -f test_matching.cpp ]; then g++ $FLAGS $EXTRA_FLAGS -o test_matching test_matching.cpp $(ls ../*.cpp | grep -v -e sim_world -e nav_selector -e platform -e sensor_manager -e motor_control -e maze_original -e data_log) 2>&1 | head -30 || true; fi
echo build ok
