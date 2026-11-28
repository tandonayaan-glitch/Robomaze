#!/bin/bash
# Regression / acceptance tests for V2 (and an informational run of V1). Run ./build.sh first.
# PASS rules for V2:  goal mazes -> GOAL ;  explore runs -> EXPLORATION COMPLETE with nodes==expected ;
#                     collisions==0, falseMatches==0, dupNodes==0 (explore runs).
cd "$(dirname "$0")"
pass=0; fail=0
check() {  # $1 = label, rest = run_sim args
  local label="$1"; shift
  local line; line=$(timeout 600 ./run_sim "$@" --cap-ms 900000 | grep -E "^RESULT|FALSE")
  local res; res=$(echo "$line" | grep RESULT)
  local ok=1
  echo "$res" | grep -q "collisions=0" || ok=0
  echo "$res" | grep -q "falseMatches=0" || ok=0
  if echo " $* " | grep -q -- "--explore"; then
    echo "$res" | grep -q 'outcome="EXPLORATION COMPLETE"' || ok=0
    local n e; n=$(echo "$res" | sed -n 's/.* nodes=\([0-9]*\).*/\1/p'); e=$(echo "$res" | sed -n 's/.*expected=\([0-9]*\).*/\1/p')
    [ "$n" = "$e" ] || ok=0
    echo "$res" | grep -q "dupNodes=0" || ok=0
  else
    echo "$res" | grep -q 'outcome="GOAL"' || ok=0
  fi
  if [ $ok = 1 ]; then pass=$((pass+1)); echo "PASS  $label"; else fail=$((fail+1)); echo "FAIL  $label"; echo "      $line"; fi
}
NAMES=(corridor t_junction four_way dead_end_branch circular_ring multi_loop_goal multi_loop_explore loop_back_to_junction backtracking_tree similar_junctions)
echo "== V2: every maze, full exploration, 4 noise seeds =="
for m in 0 1 2 3 4 5 6 7 8 9; do for seed in 1 2 3 4; do check "maze $m ${NAMES[$m]} seed $seed" --maze $m --algo 2 --explore --seed $seed; done; done
echo "== V2: reach the goal (goal mazes) =="
for m in 0 1 2 3 5 7 8 9; do check "goal maze $m ${NAMES[$m]}" --maze $m --algo 2; done
echo "== V2: harsh gyro/turn conditions (bias 2.5 dps, turn rate +10%) =="
for m in 4 5 7 9; do check "harsh maze $m ${NAMES[$m]}" --maze $m --algo 2 --explore --gyro-bias 2.5 --turn-err 10 --seed 7; done
echo; echo "V2 summary: $pass passed, $fail failed"
[ $fail = 0 ]
