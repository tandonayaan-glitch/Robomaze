#!/bin/bash
# Builds the host simulation runner + unit tests (PC only; needs g++ and python3).
set -e
cd "$(dirname "$0")"
python3 gen_mazes.py ../sim_mazes.h > /dev/null
SRC=$(ls ../*.cpp)
FLAGS="-std=c++11 -O1 -Wall -Wextra -Wno-unused-variable -Wno-unused-function -DHOST_BUILD=1 -DSIMULATION_MODE=1 -I. -I.."
g++ $FLAGS $EXTRA_FLAGS -o run_sim run_sim.cpp $SRC
if [ -f test_matching.cpp ]; then g++ -std=c++11 -I. -I.. -o test_matching test_matching.cpp ../loop_detection.cpp ../maze_memory.cpp; fi
echo build ok
