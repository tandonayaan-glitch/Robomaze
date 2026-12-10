#!/bin/bash
# Builds and runs the OLED page layout check on the PC.
set -e
cd "$(dirname "$0")"
FLAGS="-std=c++11 -O1 -Wall -Wno-unused-variable -Wno-unused-function -DHOST_BUILD=1 -DSIMULATION_MODE=1 -I. -I.."
OTHERS=$(ls ../*.cpp | grep -v -e display.cpp)
g++ $FLAGS -o test_display test_display.cpp $OTHERS
./test_display
