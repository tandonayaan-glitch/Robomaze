#!/usr/bin/env python3
"""Generates V1.ino and V2.ino (one self-contained Arduino file each) from the modular sources.
Run from anywhere:  python3 dev/host_test/make_single.py   -> writes V1.ino and V2.ino in the repo root.
The modular sources stay the single source of truth for the PC tests; the .ino files are generated."""
import os, re
src = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')      # dev/ (modular sources)
root = os.path.join(src, '..')                                              # repo root (V1.ino / V2.ino are written here)
def rd(n): return open(os.path.join(src, n)).read()

def strip(name, text):
    out = []
    for ln in text.splitlines():
        s = ln.strip()
        if s == '#pragma once': continue
        m = re.match(r'#include\s+"([^"]+)"', s)
        if m:
            if m.group(1) == 'sim_mazes.h':
                out.append('// ---- generated maze tables (sim_mazes.h) ----'); out.append(strip('sim_mazes.h', rd('sim_mazes.h'))); continue
            continue          # other project includes are not needed: everything is in this file
        out.append(ln)
    return '\n'.join(out).strip('\n')

COMMON_H = ['sensor_config.h']
V1 = dict(out='V1.ino', title='VERSION 1 - ORIGINAL maze solver (greedy reactive, ultrasonic only, timed turns)',
  headers=['sensor_config.h','data_log.h','platform.h','motor_control.h','sensor_manager.h','sim_world.h','maze_original.h'],
  cpps=['data_log.cpp','motor_control.cpp','platform.cpp','sensor_manager.cpp','sim_world.cpp','maze_original.cpp'],
  init='origInit', step='origStep')
V2 = dict(out='V2.ino', title='VERSION 2 - EVERYTHING: ORIGINAL (V1) + SMART (V2) algorithms + selector, in one sketch',
  headers=['sensor_config.h','data_log.h','maze_smart_config.h','platform.h','motor_control.h','sensor_manager.h','sim_world.h','imu_mpu.h','heading_tracker.h','maze_memory.h','loop_detection.h','maze_original.h','maze_smart.h','nav_selector.h','display_font.h','display.h'],
  cpps=['data_log.cpp','display.cpp','motor_control.cpp','platform.cpp','sensor_manager.cpp','sim_world.cpp','imu_mpu.cpp','heading_tracker.cpp','maze_memory.cpp','loop_detection.cpp','maze_original.cpp','maze_smart.cpp','nav_selector.cpp'],
  init='navInit', step='navStep', selector=True)

def build(v):
    parts = ['// =============================================================================',
             '//  ' + v['title'],
             '//  GENERATED FILE (host_test/make_single.py) - one self-contained sketch, no other files needed.',
             '//  Edit pins/thresholds in the "sensor_config" section below. Dummy pins: replace before use.',
             '//  Serial Monitor (115200): x = emergency stop, r = restart after stop/error.',
             v.get('selector') and '//  Pick the algorithm with NAV_ALGORITHM (1 = original, 2 = smart) or at run time: send x, then 1 or 2. Only one is active at a time.' or '//  Contains only this algorithm, so nothing else can drive the motors.',
             '// =============================================================================']
    for n in v['headers'] + v['cpps']:
        t = strip(n, rd(n))
        if n == 'platform.cpp' and not v.get('selector'):        # no algorithm selector in a single-version sketch
            t = re.sub(r'\n\s*else if \(c == \'[12]\'\) algoReq = [12];', '', t)
            t = t.replace('static uint8_t algoReq = 0;\n', '').replace('uint8_t platformAlgoRequested() { uint8_t a = algoReq; algoReq = 0; return a; }\n', '')
        if n == 'maze_original.cpp' and v.get('selector'):   # keep V1's file-local names (state vars, helpers) apart from V2's
            t = ('namespace v1impl {   // V1 code, text unchanged; only wrapped so its private names cannot collide with V2\n' + t + '\n}  // namespace v1impl\n'
                 'void origInit() { v1impl::origInit(); }\nvoid origStep() { v1impl::origStep(); }\nvoid origHalt() { v1impl::origHalt(); }\n'
                 'bool origFinished() { return v1impl::origFinished(); }\nconst char* origStateName() { return v1impl::origStateName(); }\nconst char* origOutcome() { return v1impl::origOutcome(); }')
        if n == 'sim_world.cpp':       # file-local names that collide once all .cpp files share one translation unit
            t = re.sub(r'\bbias\b', 'simGyroBias', t)
        if n == 'sensor_config.h' and v.get('selector'):
            t = t.replace('#define NAV_ALGORITHM 1 ', '#define NAV_ALGORITHM 2 ')
        if n == 'sensor_config.h' and not v.get('selector'):
            t = re.sub(r'#ifndef NAV_ALGORITHM\n#define NAV_ALGORITHM[^\n]*\n#endif\n?', '', t)
        if n == 'platform.h' and not v.get('selector'):
            t = re.sub(r'uint8_t\s+platformAlgoRequested\(\);[^\n]*\n', '', t)
        parts.append('\n// ' + '=' * 77 + '\n//  section: ' + n.replace('.h', ' (declarations)').replace('.cpp', ' (code)') + '\n// ' + '=' * 77 + '\n' + t)
    parts.append('\n// ' + '=' * 77 + '\n//  setup / loop\n// ' + '=' * 77)
    sim = '#if SIMULATION_MODE\n  simInit(0);\n  Serial.println(F("*** SIMULATION MODE - virtual maze, no hardware is driven ***"));\n#endif\n'
    parts.append('void setup() {\n  platformInit();\n' + sim + '  %s%s;\n}\n\nvoid loop() {\n  %s();\n}\n' % (v['init'], '(NAV_ALGORITHM)' if v.get('selector') else '()', v['step']))
    open(os.path.join(root, v['out']), 'w').write('\n'.join(parts))
    print('wrote', v['out'])
build(V1); build(V2)
