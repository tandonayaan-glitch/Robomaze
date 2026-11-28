# V1 (original) vs V2 (smart) – navigation logic

| | V1 – original | V2 – smart |
|---|---|---|
| Sensors | 4 ultrasonics (rear optional) | same ultrasonics + MPU gyro |
| Turning | open-loop, timed (`TURN_90_MS`) | closed-loop on gyro heading, with turn record (prev/new heading, angle, 90/180/other) |
| Heading | none | gyro bias calibration, zero-rate update at stops, snap to 90° (orthogonal maze assumed). No accelerometer/magnetometer fusion: an accelerometer can't observe yaw and no magnetometer is assumed |
| Memory | none (only recent opening trackers) | graph of nodes (start, junction, corner, dead end) and exits; per-node fingerprint |
| Decision | fixed rule priority 1–7, right-hand preference | prefer unexplored exits (right-hand preference configurable), else BFS backtrack to the nearest node with an unexplored exit |
| Place recognition | none | fingerprint of F/L/R/B distances + states, compared in the world frame with tolerances and a rotation search; rotated matches rejected when heading is trusted |
| Merging | never | never on a single similar reading: needs a known edge, or a chain of `CONFIRM_STEPS` consistent nodes, or forced loop recovery (logged) |
| Loops | not detected; can circle forever | detected via fingerprint closure and route-history repeats; recovery forces a decision |
| Distance | estimated from speed × time for opening width | none used; side openings detected by duration only, no distance claimed |
| Dead ends | turn around, count protection | node is marked dead, backtrack |
| Safety | e-stop, error on all-blocked, endless-turn / repeated-dead-end stops | same, plus invalid-heading and graph-full errors |
| Goal | not detected | not detected on hardware (explores everything); simulator stops at `G` |
| RAM | tiny | about 36 bytes/node (864 bytes at `MAX_NODES` 24) |
| Hardware needed | ultrasonics + motors | + MPU (6050-compatible assumed) |

## Simulation results (virtual 20 cm-cell mazes, noise on, 15 min virtual cap)

| maze | V1 | V2 |
|---|---|---|
| corridor | goal 6 s | goal 7 s |
| t_junction | stops: front sensor invalid | goal 18 s |
| four_way | goal 26 s | goal 28 s |
| dead_end_branch | timeout | goal 18 s |
| multi_loop_goal | timeout | goal 101 s |
| loop_back_to_junction | timeout | goal 42 s |
| backtracking_tree | timeout | goal 56 s |
| similar_junctions | timeout | goal 30 s |

With a +8 % turn-rate error, V1 stops on "repeated dead ends" in 5 of 8 mazes and times out in the other 3 (2 of them with collisions in the multi-loop mazes). V2 still reaches the goal in all 8 with no collisions.

V2 acceptance suite (`host_test/run_tests.sh`): 52/52 passed. Every maze explored fully, node count equal to ground truth, 0 false matches, 0 duplicate nodes, 0 collisions, over 4 noise seeds and under +10 % turn error with 2.5 °/s gyro bias. Fingerprint unit tests: 21/21.

V1 was run for information only. Its source is unchanged (checksums verified).

## Caveats

* These are simulator results. The simulator is kinematic and simple, so real runs will differ and need re-tuning.
* V1 failing the T-junction maze is a consequence of its rules and the simulator's geometry, not a claim that V1 is broken for every maze.
* V2 can still be fooled by perfectly periodic mazes; see README "Known limits".
