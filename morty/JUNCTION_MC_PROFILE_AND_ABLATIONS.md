# Task-11 Junction Model: Profile, Ablations and Negative Results

Date: 2026-12-17. Windows, bundled nuXmv 2.1.0 (`external/win32`, MathSAT backend), native library
`bin/VFM_MAIN_LIB.dll`. Measured on the working tree at HEAD `6c0affc` plus the compact-location-state change. With
that change switched off, the generated model equals HEAD's (see [LOCATION_STATE_EVALUATION.md](LOCATION_STATE_EVALUATION.md)).

This file records the evidence behind the compact location state and everything else that was measured while
looking for the next junction speed-up, including what did **not** work, so that none of it has to be repeated. The
optimization itself, its validation and its caveats are in [LOCATION_STATE_EVALUATION.md](LOCATION_STATE_EVALUATION.md);
the hand-off summary is in [JUNCTION_MC_OPTIMIZATION_DISCUSSION.md](JUNCTION_MC_OPTIMIZATION_DISCUSSION.md).

The measurements were done with scratch tools under `tmp/t11bench` (git-ignored, not part of the repository). Their
behavior is described under [Tooling Notes and Pitfalls](#tooling-notes-and-pitfalls) so that they can be rebuilt.

## Conclusions in Brief

1. A full eight-car replan is dominated by the first satisfiable BMC depth: 51 of 61.9 s (82%) in the original model
   and 10.2 of 13.1 s (78%) in the compact one. The unsatisfiable depths below it cost 10.7 s and 2.8 s in total.
2. About 95% of the original solve time is interaction between cars. Removing every pair interaction (crossings,
   same-seclet and same-route logic) solves the first query in 3.5 s instead of 61.9 s at the same depth. The 64
   crossing invariants alone are worth only 1.05x; they were already factored by `FACTORED_CROSSING_CHECKS`.
3. No single block of the pair logic carries the cost. Removing all same-seclet and same-route statements (144) gives
   3.4x, but removing any one of its four sub-blocks gives 0.94x to 1.24x.
4. Adding redundant constraints does not help (0.96x to 1.11x). Removing structure does: constant folding of
   location flags that no car can use plus `FALSE` same-seclet definitions for pairs without a common section gives 4x
   to 7x. nuXmv folds the constants, so deleting the then-vacuous pair statements is not faster than keeping them.
5. Finite integer types are a trap: a finite lane coordinate (0 to 4) gains 1.2x, but finite velocity and position
   types are more than 6x slower (aborted).
6. Lane changes are not the cost. Forcing a longer plan (`env.cnt >= m`) is slower (earlier session). Starting cars
   closer to the junction shortens the first plan by 20 to 40% but cannot do much more (earlier session).
7. At the cycle level, full queries are 90% to 97% of the model-checking time. With the current settings the shortcut
   hits in only 3 to 5 of 40 cycles. A full query costs 36 to 40 s in the original model and 6 to 8 s in the compact
   one; a shortcut probe costs about 1.05 s and 0.47 s.
8. Everything outside model checking costs about 0.8 to 0.9 s per cycle, which is about 10% of a compact cycle.
9. Not explored: other BMC algorithms and MathSAT options, a re-profile of the compact model, and the effect of the
   shortcut and recycling settings on the now cheaper full queries (see [Next-Step Candidates](#next-step-candidates)).

## Measurement Conditions

### Operating point

All eight-car measurements use `master_templates/task_11.tpl.json` on top of the central `envmodel_config.tpl.json`
as they were on 2026-12-17 (the central file selects task 7; the harness forced task 11):

| Setting | Value |
|---|---|
| Cars / lanes / sections | 8 non-egos (even cars road 0 to 1, odd cars road 2 to 3), 3 lanes, 4 sections of length 100 |
| Connectors in the road graph | 0 to {1, 3}, 2 to {3, 1}; sections 1 and 3 have none (`MAXOUTGOINGCONNECTIONS` = 2) |
| Add-on | `UCD_ADDONS` forbids the turn connectors 0 to 3 and 2 to 1 and requires `v >= UCD_JUNCTION_MIN_SPEED` (0) |
| Goal | every even car on section 1 and every odd car on section 3, each with `abs_pos > 5` |
| Vehicle boxes | 16 configurations (`vehlen` and `vehwidth` 6 to 9), tried in priority order, 9x9 first |
| Speeds | `MAXSPEEDNONEGO` 20; start speeds 10 to 15 (`MINSTARTSPEEDNONEGO_UCD`, `MAXSTARTSPEEDNONEGO_UCD`) |
| Model step | 0.5 s (see the swept-check notes in `morty/TODO.txt`) |
| Bound / selection / solver | `BMC_CNT` 40, `UCD_MC_SELECTION` `priority`, `UCD_PERSISTENT_SOLVER` true, `UCD_ROUND_INPUTS` true |
| Shortcuts | `UCD_USE_SHORTCUT` true, `UCD_SHORTCUT_BMC_SLACK` 2, `UCD_SHORTCUT_PROBE_POINTS` 3, `UCD_SHIFT_TO_PLAN_*` all 0 |
| Recycling | one car at a time (`UCD_JUNCTION_BATCH_RECYCLING` false), reaction time 1, clearance 1, junction margin -12, preferred offset -5 |
| Encoding | `UCD_COMPACT_ENCODING` and `FACTORED_CROSSING_CHECKS` true; `ALLOW_ZEROLENGTH_SECTIONS` false; `MODEL_INTERSECTION_GEOMETRY` on |

The closed-loop results depend on this operating point, mainly on the shift settings and the recycling mode (see
[Cycle-Level Economics](#cycle-level-economics)).

### Queries and solver

- Twelve offline queries: the observation blocks (`-- INIT CONSTRAINTS` to `-- EO INIT CONSTRAINTS`) of seed 110
  cycles 0 to 2 and seed 111 cycles 0 to 8 of baseline closed-loop runs with the original model. Each block is about
  2.5 KB (per car: `abs_pos`, `v`, `on_straight_section`, `traversion_from`, `traversion_to`, `lane_b0` to `lane_b2`,
  plus `ego.abs_pos`). First witness depths: 11, 10, 10 | 12, 11, 10, 9, 9, 7, 8, 8, 7.
- The 9x9 configuration only, with the full eight-car goal and bound 40.
- Solver command as in the generated `script.cmd`: `go_msat`, then `msat_check_invar_bmc -i -a falsification -k 40`.
  The persistent backend ([persistent_solver.py](persistent_solver.py)) keeps one parsed and encoded session per
  model and moves the observation block into the checked property via frozen copies.

### Load and noise

- Machine: AMD Ryzen 5 5600X (6 cores, 12 threads), 48 GB RAM, Windows 11 Pro. A nuXmv process on the original model
  uses about 190 to 320 MB. Seven parallel solver processes exceed the six physical cores.
- Timings of one query vary by about 20% between repetitions, and they depend heavily on how many solver processes run
  at once: the first query took 145 s with seven solver processes in parallel and 62 s alone. The ablation rounds below
  were run with 2 to 7 processes in parallel, one repetition each. Only the ranking within a round is meaningful, and
  ratios between rounds are not comparable.
- Repeatability on the idle machine (the same query in separate evaluator runs): s111 c8 took 8.9, 9.1, 9.9 and 11.3 s
  in the original and 1.95 to 2.4 s in the compact model; s111 c5 took 10.7, 11.1 and 11.4 s and 1.75 to 1.98 s.
- The clean comparison of original and compact is the idle-machine evaluator run in
  [LOCATION_STATE_EVALUATION.md](LOCATION_STATE_EVALUATION.md): 474.8 s versus 82.7 s (5.7x).

## Cost Profile

### Per-depth profile of the first query

Seed 110, cycle 0, depth 11 first satisfiable, one persistent session alone on the machine; `go_msat` took 0.2 s in
both models. "Cumulative" is the time at which the depth was finished.

| Depth | Original cumulative | Original step | Compact cumulative | Compact step |
|---:|---:|---:|---:|---:|
| 0 | 0.03 s | 0.03 s | 0.05 s | 0.05 s |
| 1 | 0.13 s | 0.10 s | 0.13 s | 0.07 s |
| 2 | 0.24 s | 0.11 s | 0.20 s | 0.07 s |
| 3 | 0.36 s | 0.13 s | 0.26 s | 0.06 s |
| 4 | 0.50 s | 0.13 s | 0.36 s | 0.10 s |
| 5 | 0.66 s | 0.16 s | 0.44 s | 0.08 s |
| 6 | 0.85 s | 0.19 s | 0.58 s | 0.14 s |
| 7 | 1.14 s | 0.29 s | 0.75 s | 0.18 s |
| 8 | 3.06 s | 1.92 s | 0.85 s | 0.09 s |
| 9 | 3.40 s | 0.34 s | 2.75 s | 1.90 s |
| 10 | 10.68 s | 7.28 s | 2.84 s | 0.09 s |
| 11 (satisfiable) | 61.72 s | 51.04 s | 12.99 s | 10.15 s |

The compact model is 4.7x faster in total, 3.8x on the unsatisfiable depths and 5.0x on the satisfiable one. A step of
about 1.9 s appears at depth 8 in the original and at depth 9 in the compact model; its cause is unknown.

### Baseline cost per cycle in closed loop

Short closed-loop runs, model-checking seconds per cycle (R: a car was recycled in that cycle). The first two rows are
the original model, the last one the compact model:

| Run | Cycles | MC seconds per cycle | MC total |
|---|---:|---|---:|
| seed 110 (`cur8_s110`) | 3 | 62.9, 45.4, about 52 | 160.5 s |
| seed 111 (`cur8_s111`) | 12 | 79, 98, 51, 26, 31, 15 R, 31, 38, 20 R, 57, 40 R, 32 R | about 518 s, wall 634 s |
| seed 111, compact (`cmp8_s111`) | 12 | 18, 15, 12, 10, 8, 7 R, 6 R, 8, 0 (shortcut), then three more | 108.0 s, wall 205.7 s |

In the seed-110 run the two shortcut probes per cycle (6 probes in three cycles, 5.4 s in total) all missed. In the
seed-111 baseline no cycle was served by a shortcut. The compact run had one shortcut hit, 11 full queries, 5 recycling
cycles and no blind or crashed step.

### Cycle-level economics

The five 40-cycle runs (summaries of the harness; wall time, MC total and shortcut hits are the same data as in
[LOCATION_STATE_EVALUATION.md](LOCATION_STATE_EVALUATION.md), which also lists medians, p90 and maxima):

| Run | Wall | Cycle total | MC total | Shortcut probes (hits, seconds) | Full queries (hits, seconds) | Cycles by shortcut | Recycling cycles | Selected priorities |
|---|---:|---:|---:|---|---|---:|---:|---|
| Original, seed 110 | 2,180 s | 2,062 s | 2,030 s | 73 (5, 76.6 s) | 54 (35, 1,953 s) | 5 | 21 | 0, 1, 2 |
| Original, seed 113 | 1,631 s | 1,516 s | 1,484 s | 45 (4, 47.1 s) | 36 (36, 1,437 s) | 4 | 23 | 0 |
| Compact, seed 110 | 446 s | 374 s | 337 s | 68 (5, 33.2 s) | 48 (35, 304 s) | 5 | 21 | 0, 1, 2 |
| Compact, seed 112 | 445 s | 368 s | 332 s | 53 (3, 24.6 s) | 40 (37, 308 s) | 3 | 21 | 0, 1 |
| Compact, seed 113 | 378 s | 295 s | 260 s | 42 (5, 18.9 s) | 37 (35, 241 s) | 5 | 23 | 0, 1 |

Derived figures:

- A full query costs 36.2 s and 39.9 s on average in the original model and 6.3 s, 7.7 s and 6.5 s in the compact one.
  A shortcut probe costs 1.05 s and 0.47 s. Full queries are 96% and 97% of the MC time of the original runs and 90% to
  93% of the compact runs.
- Full queries that found no plan (for example 19 of 54 in the first run) are most likely boxes of the priority cascade
  that did not fit; an earlier session saw the largest box rejected in about 5 s and the next smaller one used. Their
  cost is included in the full-query seconds.
- Model-checking time is not everything per cycle: cycle total minus MC total is 0.80 s (original) and 0.88 to 0.92 s
  (compact) per cycle. Wall minus cycle total, the start-up and shutdown outside the cycle loop, is 115 to 118 s
  (original) and 72 to 82 s (compact).
- The observation blocks of the original and compact runs are identical in cycle 0 only; from cycle 1 on the plans
  differ, so the two models drive different trajectories.
- With `UCD_SHIFT_TO_PLAN_*` at 0 and one-car-at-a-time recycling, a probe rarely matches the stored plan. Earlier
  sessions saw the opposite with shifts at 1 and batched recycling (see [Earlier Measurements](#earlier-measurements-sessions-of-dec-4-to-5)).

## Model Anatomy (Original, Eight Cars)

Size of the generated original `EnvModel.smv` for the 6x6 vehicle-box configuration (951,501 bytes, 15,070 lines; the
9x9 model from the same templates has 951,502 bytes, the configurations differ only in vehicle-size constants). The
statement kinds are counted by keyword, so these counts differ from the normalized statement counts used elsewhere:

| Kind | Statements | Bytes |
|---|---:|---:|
| `DEFINE` | 665 | 364,845 |
| `ASSIGN` | 41 | 326,244 |
| `INVAR` | 572 | 128,882 |
| `TRANS` | 249 | 88,387 |
| `VAR` | 172 | 15,849 |
| `FROZENVAR` | 36 | 10,931 |
| `INIT` | 52 | 6,851 |

Largest `DEFINE` families (count, bytes in total): the 64 factored pair predicates
`veh_i_on_a_to_b_and_veh_j_on_c_to_d_overlapping` (132,032); the shared crossing predicates
`veh_i_crossing_..._lane_k_first` and `..._second` (200 each, 37,520 and 37,720); the 56 `veh_i_and_veh_j_on_same_seclet`
(8,064); the 56 `..._laterally_overlapping` (4,648); the 28 lateral distances (3,668) and 28 normalized lateral
distances (3,472).

Largest `INVAR`/`TRANS` families (count, bytes): `TRANS will_arrive_at_next_seclet_in_next_cycle -> ...` (8, 38,136);
`TRANS next(is_traversing_from_sec_a_to_sec_b) = 1 -> next(v) <= ...` (96, 27,264); the same-seclet ordering invariant
"may not jump over each other" (28, 19,455); `INVAR is_traversing_from_sec_a_to_sec_b = 1 -> lane_single` (96, 18,608);
the same-route station invariants (56, 16,872); connector flag equivalences (96, 14,237); `TRANS next(is_traversing...) = 1
-> next(lane_single)` (96, 11,056); "may not collide" (28, 8,064).

The `ASSIGN` text is 326,244 bytes. Its biggest part are the 96 `next(is_traversing_from_sec_a_to_sec_b)` rules, 1,911
bytes each in raw text (about 183 KB: entry cases from both section ends, three lane cases for leaving the connector
and the default), followed by the 32 `next(is_on_sec_n)` rules and the position updates.

What the compact model removes (multiset difference of normalized statements of the 9x9 model, 4,377 to 2,985; 1,524
statements only in the original, 132 only in the compact model):

| Only in the original | Statements |
|---|---:|
| 88 dead connector flags: declaration, `next()` rule header, default branch, `esac`, `INVAR ... -> lane_single`, two `TRANS` rules (7 per flag) | 616 |
| Their `next()` case branches that leave the connector (three lane cases and the `next_abs_pos < 0` case) | 536 |
| Their `next()` case branches that enter the connector from a section end | 264 |
| 16 dead section flags: declaration, `next()` rule header, one branch, default branch, `esac` | 80 |
| Same-seclet `DEFINE`s of the 16 pairs without a common section (now `FALSE`) | 16 |
| Unbounded lane coordinate declarations (now `0 .. 4`) | 8 |
| `ASSIGN` keyword artifacts (the keyword merges into the next statement) | 4 |
| **Total** | **1,524** |

| Only in the compact model | Statements |
|---|---:|
| Constant connector flag definitions `DEFINE ... := 0` | 88 |
| Constant section flag definitions | 16 |
| `DEFINE veh_i_and_veh_j_on_same_seclet := FALSE` | 16 |
| Finite lane coordinate declarations | 8 |
| `ASSIGN` keyword artifacts | 4 |
| **Total** | **132** |

The pair statements (spacing, ordering, collision) of the cross-route pairs stay in the model; they become vacuous
through the `FALSE` definitions and nuXmv folds them.

## Ablation Catalogue

### How the variants were made

All variants are text edits of the generated original `EnvModel.smv` for the 9x9 configuration (951,502 bytes), made
by a scratch script. Statements are split at `;` after comments are removed. "Dropped" means whole statements were
deleted from the model; "added" means lines were appended. The solver ran each variant on the same observation
blocks with the persistent backend and bound 40. Every variant found the same first witness depth as the unmodified
model on every query it completed (read off the printed depths), except `nolane` (depth 13 instead of 11 on c0).
The scratch tool's own mismatch check compares only variants inside one process and was vacuous, because every
variant ran in its own process.

| Variant | Definition |
|---|---|
| `nocross` | drop the 64 crossing invariants `INVAR cnt = 0 \| !veh_i_on_a_to_b_and_veh_j_on_c_to_d_overlapping;` |
| `noself` | drop the 8 self-pair crossing invariants (i = j) |
| `nosame` | drop all same-seclet and same-route statements (144) = `no_arrival` + `no_jump` + `no_collide` + `no_sameroute` |
| `no_arrival` (32) | drop the `will_arrive_at_{next,previous}_seclet_in_next_cycle` `TRANS` and `has_arrived_at_..._in_last_cycle` `INVAR` rules |
| `no_jump` (28) | drop the same-seclet "may not jump over each other" invariants (those mentioning `prev_abs_pos`) |
| `no_collide` (28) | drop the same-seclet "may not collide" invariants (`> (veh_length ...)`) |
| `no_sameroute` (56) | drop the same-route different-seclet station invariants (`station_on_straight_route_..., <= veh_length`) |
| `nointeract` | drop `nocross` and `nosame` together (208) |
| `deadinvar` | add 80 `INVAR flag = 0` lines for all connector flags except 0 to 1 and 2 to 3 |
| `routepin` | add 8 `INVAR !on_straight_route_c_to_d` lines (each car is not on the other road's route) |
| `routeprune_inv` | `routepin` plus drop the 80 pair statements that the fixed routes make vacuous: all crossing invariants except those of an even car on route 0 to 1 against an odd car on route 2 to 3, and the same-seclet collision and ordering invariants of cars of different parity |
| `deadremove` | make the flags of all connectors except 0 to 1 and 2 to 3 constant (`VAR` to `DEFINE ... := 0`), drop their `next()` rules, `TRANS` and `INVAR` lines (160 edits, 240 statements) |
| `deadgraph` | the same, but keep the four connectors the road graph has (0 to 1, 0 to 3, 2 to 1, 2 to 3) (128 edits, 192 statements) |
| `fin_lane` | declare `lane_coordinate` as `0 .. 4` (8 cars) |
| `fin_lane_v` | additionally `v : -40 .. 40` |
| `fin_lane_v_pos_cnt_norel` | additionally `abs_pos` and `prev_abs_pos : -50 .. 500`, `cnt : 0 .. 100`, and remove `prev_rel_pos` |
| `gchain` | add a redundant global-progress chain per car (`gD' = gD + v'`, `station = gS0 + gD` on the car's route; 58 lines) |
| `bounds` | add explicit per-seclet position bounds as invariants (48); `gbounds` = `bounds` + `gchain` |
| `nolane` | add `TRANS next(lane_coordinate) = lane_coordinate` for every car (no lane changes) |
| `stationcol` | replace the 144 same-seclet and same-route statements by 128 global-station invariants (collision and ordering on straight routes); `stationcol_nojump` adds only 72 (collision), dropping the ordering rule |
| `mergeab` | merge same-seclet collision and same-route collision into one station-based invariant per pair and route (84 dropped, 56 added) |
| `routeclass` | per-car allowed sections by parity (even 0 and 1, odd 2 and 3): dead flags constant, dead statements dropped, vacuous cross-route pair statements dropped (208 flag edits, 264 + 124 statements) |
| `routeflags` | the same flag folding as `routeclass` but no pair statements dropped |
| `routeflags_ss` | `routeflags` plus `DEFINE veh_i_and_veh_j_on_same_seclet := FALSE` for the 16 cross-parity pairs |
| `+` | variants chained, e.g. `deadremove+fin_lane+routeprune_inv` |
| compact (template) | what `COMPACT_LOCATION_STATE`, `NONEGO_ALLOWED_SECTIONS` and `FINITE_LANE_COORDINATE` generate (the final implementation) |

### Results by round

Times are seconds for one repetition. "Base" is the unmodified model in the same round, so under the same load. The
number of parallel solver processes is approximate. Speedup is base over variant.

| Round | Queries | Parallel | Variant | Times (s) | Base (s) | Speedup | Verdict |
|---|---|---:|---|---|---|---:|---|
| 1 | s110 c0 | 7 | `nocross` | 98.0 | 102.8 | 1.05x | crossings are cheap |
| 1 | s110 c0 | 7 | `noself` | 92.3 | 102.8 | 1.11x | |
| 1 | s110 c0 | 7 | `nosame` | 29.8 | 102.8 | 3.45x | relaxation, locates the cost |
| 1 | s110 c0 | 7 | `deadinvar` | 106.9 | 102.8 | 0.96x | redundant invariants do not help |
| 1 | s110 c0 | 7 | `routepin` | 105.5 | 102.8 | 0.97x | |
| 1 | s110 c0 | 7 | `routeprune_inv` | 71.1 | 102.8 | 1.45x | |
| 2 | s110 c0 | 5 | `no_arrival` | 97.9 | 95.2 | 0.97x | no sub-block dominates |
| 2 | s110 c0 | 5 | `no_jump` | 101.4 | 95.2 | 0.94x | |
| 2 | s110 c0 | 5 | `no_collide` | 77.0 | 95.2 | 1.24x | |
| 2 | s110 c0 | 5 | `no_sameroute` | 98.8 | 95.2 | 0.96x | |
| 3 | s110 c0 to c2 | 2 | `routeprune_inv` | 58.4, 57.8, 35.9 (152.1) | 83.4, 46.6, 45.0 (174.9) | 1.15x | the single-query 1.45x of round 1 was not reproduced |
| 4 | s110 c0, c1 | 5 | `deadremove` | 82.2, 47.6 (129.8) | 99.1, 56.7 (155.9) | 1.20x | |
| 4 | s110 c0, c1 | 5 | `fin_lane` | 84.9, 44.2 (129.1) | 99.1, 56.7 (155.9) | 1.21x | |
| 4 | s110 c0, c1 | 5 | `fin_lane_v` | killed after 11 min at depth 8 | about 100 s | over 6x slower | finite velocity is a trap |
| 4 | s110 c0, c1 | 5 | `fin_lane_v_pos_cnt_norel` | killed after 11 min at depth 8 | about 100 s | over 6x slower | finite positions are a trap |
| 5 | s110 c0 to c2 | 2 | `gchain` | 87.7, 64.4, 83.0 (235.1) | 98.5, 74.1, 86.3 (258.9) | 1.10x | |
| 6 | s110 c0 to c2 | 3 | `bounds` | 72.2, 60.0, 51.1 (183.3) | 86.4, 52.8, 53.2 (192.3) | 1.05x | |
| 6 | s110 c0 to c2 | 3 | `gbounds` | 67.5, 57.6, 47.7 (172.8) | 86.4, 52.8, 53.2 (192.3) | 1.11x | |
| 7 | s110 c0 to c2 | 1 + closed-loop run | `nolane` | c0: 94.8 (depth 13); c1, c2: infeasible within bound 40 after 13.7 and 14.1 | about 85 to 100 | not faster | two of three queries lose all plans |
| 8 | s110 c0, c1 | 1 + closed-loop run | `nointeract` | 3.5 (depth 11), 2.7 (depth 10) | 61.9 solo | 17.7x | per-car dynamics cost 3.5 s |
| 9 | s110 c0 to c2 | 2 + closed-loop run | `stationcol` | 60.2, 41.1, 44.8 (146.1) | 174.9 (round 3 base) | 1.20x | relaxation, not equivalent |
| 9 | s110 c0 to c2 | 2 + closed-loop run | `stationcol_nojump` | 49.3, 30.7, 35.2 (115.2) | 174.9 | 1.52x | drops the ordering rule: unsafe |
| 10 | s110 c0 to c2 | 3 + closed-loop run | `deadremove+fin_lane` | 60.3, 38.8, 36.6 (135.6) | 90.2, 52.2, 49.4 (191.8) | 1.41x | |
| 10 | s110 c0 to c2 | 3 + closed-loop run | `deadremove+fin_lane+routeprune_inv` | 43.8, 31.0, 18.5 (93.3) | 191.8 | 2.06x | |

`mergeab` and `mergeab+deadgraph+fin_lane` were started in round 11 and killed after one and two queries to free the
machine, without usable results.

### The twelve-query benchmark (round 11)

Seven variants were started together (7 parallel solver processes, 5 after two were stopped), then two more, then
the template-generated compact model; the original model was timed under the heaviest load, so the ratios are
inflated. Seconds per query, in the order s110 c0 to c2, s111 c0 to c8:

| Query | Depth | Base | `fin_lane` | `deadgraph` | `deadremove+fin_lane+routeprune_inv` | `routeclass+fin_lane` | `routeflags+fin_lane` | `routeflags_ss+fin_lane` | Compact (template) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| s110 c0 | 11 | 145.3 | 126.3 | 127.8 | 73.5 | 45.5 | 50.9 | 22.3 | 14.7 |
| s110 c1 | 10 | 98.8 | 67.3 | 93.0 | 50.5 | 18.4 | 23.6 | 21.3 | 12.9 |
| s110 c2 | 10 | 80.9 | 68.9 | 63.3 | 26.1 | 28.9 | 19.1 | 15.1 | 7.5 |
| s111 c0 | 12 | 165.9 | 112.0 | 153.3 | 115.6 | 39.1 | 52.6 | 20.6 | 18.2 |
| s111 c1 | 11 | 148.7 | 97.2 | 110.9 | 45.6 | 27.7 | 58.4 | 21.8 | 21.8 |
| s111 c2 | 10 | 65.9 | 64.9 | | 61.6 | 34.3 | 31.4 | 17.1 | 17.1 |
| s111 c3 | 9 | 44.3 | 36.3 | | 21.8 | 18.7 | 17.6 | 13.3 | 10.0 |
| s111 c4 | 9 | 50.4 | | | 25.2 | 21.6 | 21.7 | 14.9 | 9.3 |
| s111 c5 | 7 | 17.9 | | | 10.3 | 5.4 | 5.4 | 5.3 | 3.9 |
| s111 c6 | 8 | 28.2 | | | 24.2 | 7.7 | | 13.3 | 10.4 |
| s111 c7 | 8 | 46.7 | | | 29.2 | 8.3 | | 8.7 | 5.2 |
| s111 c8 | 7 | 22.0 | | | 9.3 | 6.1 | | 4.2 | 2.2 |
| Total | | 915.2 | | | 492.9 | 261.7 | | 177.9 | 133.1 |
| Speedup on the same queries | | | 1.31x (7 queries) | 1.17x (5) | 1.86x | 3.50x | 2.91x (9) | 5.14x | 6.87x |

Blank cells: the variant was stopped or its results were not recorded. The idle-machine evaluator run of base versus
compact (5.7x in total) is the reliable figure.

### What the results say, and what they do not

- The cost is in the interaction between cars, but not in any one sub-block of it: only the combined removal
  (`nosame`, 3.45x) or the combined folding (4x to 7x) changes the picture, while each of the four sub-blocks gives
  0.94x to 1.24x. Why the effect is not additive is not understood. One hypothesis, not tested, is that the solver
  pays for the case structure over which seclet each car is on (integer `on_straight_section` and `traversion_*`
  comparisons) as a whole.
- Constraints that only restate what is already implied (`deadinvar`, `routepin`, `gchain`, `bounds`) change little
  (0.96x to 1.11x). Making the unusable flags constants, so that the encoder sees fewer variables and branches, is what
  helps.
- Physically deleting the vacuous pair statements was not faster than leaving them in with constant `FALSE`
  definitions (`routeflags_ss`, 5.1x, versus `routeclass`, 3.5x, in the same benchmark but different loads), so the
  implementation folds with template conditions.
- Single-repetition timings under parallel load fluctuate: `routeprune_inv` showed 1.45x on one query and 1.15x on
  three. Only effects of 2x or more should be trusted from these rounds.
- The text-edited variants and the template output were not compared statement by statement, only through their
  speed-ups and through the checks of the template output described in
  [LOCATION_STATE_EVALUATION.md](LOCATION_STATE_EVALUATION.md).

## Negative Results and Dead Ends

Things that were tried and did not help, or do not work, in one list:

- Dropping the 64 crossing invariants: 1.05x. The crossing block was already shrunk by `FACTORED_CROSSING_CHECKS`.
- Removing any single sub-block of the same-seclet and same-route logic: 0.94x to 1.24x.
- Redundant invariants (dead-flag zero invariants, route pins, global-progress chain, explicit seclet bounds): at most 1.11x.
- Finite velocity, position and counter types: more than 6x slower, killed after 11 minutes. nuXmv warns that singleton
  ranges such as `time_since_last_lc` are "stored as a constant" (this appears in every run); finite ranges are encoded at
  bit level, and the variants with wide ranges were far slower than the unbounded integers.
- Forbidding lane changes (`nolane`): not faster, and two of three queries became infeasible.
- Replacing the same-route collision logic by global-station constraints: 1.2x, and with the ordering rule dropped 1.5x;
  both change the model (relaxations), so neither is acceptable as an exact optimization.
- Forcing a longer plan with `env.cnt >= m` (earlier session, first-plan query, original model): 313 s for 13 steps and
  649 s for 15 steps, against 279 s without it. Ruling out the shorter plans took 135 s and finding the 13-step plan
  144 s in that query.
- Starting the cars side by side across all three lanes (earlier session): not consistently faster (445 s in total
  with it versus 393 s without), reverted.
- Dumping the BMC problem as SMT-LIB with `msat_check_invar_bmc -d smtlib -o ...` produced no files in nuXmv 2.1.0 on
  Windows (one form reports "invalid options", the others write nothing; one ran longer than a minute and was
  killed). The solved instance therefore could not be inspected, which is why variants were made by editing the model.
- `nuXmv -pre cpp` fails on Windows ("Some of the specified preprocessors does not exist"); the model must be
  preprocessed with `external/win32/cpp.exe` first (the persistent backend does this itself).

## Earlier Measurements (Sessions of Dec 4 to 5)

These numbers come from the final reports of earlier sessions of this repository (original model, mostly
different settings), not from this work. They were not re-measured and are kept for context:

- Shortcuts for task 11 (4 cars): planning time per cycle 1.80 s to 1.62 s; full replans were 75% of the time, 85 of
  300 cycles, all after junction recycling. With `UCD_SHIFT_TO_PLAN_*` at 1 every probe hit when a stored plan existed
  (41 of 43, 40 of them at the next waypoint); the remaining full plans were caused by recycling, which drops the plan.
  Caveat reported then: with shifts at 1 the model checks collisions at the planned positions, so a car that lags its
  plan is invisible to those checks.
- Batched recycling (4 cars, shifts 1): 1.01 s to 0.69 s per cycle, but fewer and longer full plans (32 at 5.2 s instead
  of 100 at 2.7 s); slowest cycle 8.8 s to 13.4 s.
- Eight cars with batched recycling and denser respawn (a 40-cycle run, seed 110): 33 of 40 cycles by shortcut, median
  MC time 0.36 s, but the nine full queries cost 530 s of the 547 s total (p90 36 s, maximum 251 s). First plans took
  251, 170 and 135 s with the old spread-out start and 200, 110 and 82 s with a denser start; replans after each new
  group of cars took 33 to 103 s. With six cars the first plan took 25 to 27 s on all three seeds.
- The currently committed overlay starts cars with a negative junction margin and offset, so the first plan today
  (62.9 s for seed 110) is not comparable with those first-plan numbers.
- The later 200-cycle search found a configuration with eight cars, zero planner shifts and recycling margins of
  0.5 s and 1 m that ran without crashes or blind steps on seed 110; zero margins crashed at cycle 124.

## Next-Step Candidates

Ranked by how much evidence supports them. None is implemented.

1. **Re-profile the compact model.** Repeat the `nointeract`, `nosame`, `nocross` and sub-block ablations on the compact
   model (10.2 of 13.1 s of the first query are now the satisfiable depth) to see what dominates now. Cheap, and it
   decides whether encoding work is still worthwhile.
2. **Revisit the shortcut and recycling policy with cheap full queries.** Full queries are 90% to 97% of the MC time, and
   shortcut probes are cheap (about 0.5 s). Earlier sessions got 33 of 40 cycles by shortcut with shifts at 1 and batched
   recycling, but their full queries were 33 to 251 s. With full queries now about 6 s on average, a batched or
   plan-preserving recycling policy may be affordable with eight cars. It has not been measured; it changes traffic
   timing, and shifts at 1 weaken the collision checks as noted above.
3. **Other solver settings.** `falsification` is used; `dual`, `zigzag` and `een-sorensson` are available in
   `msat_check_invar_bmc`, nuXmv's default incremental algorithm is `dual`, and MathSAT options can be set through
   `set`. None was benchmarked.
4. **Exact reformulations of the remaining same-route logic.** The station-based variants suggest at most about 1.2x
   when the ordering rule is kept, so little is expected.
5. **Fewer cars or a shorter horizon.** In the earlier sessions six cars needed 25 to 27 s for the first plan and eight
   cars 82 to 200 s (original model). The compact eight-car query (13 s alone) is now in the range of the old six-car cost.

Open questions: why sub-block removals are not additive; what the 1.9 s step at depth 8 or 9 is; whether Linux timings
agree with the Windows ones.

## Tooling Notes and Pitfalls

### Working on templates on Windows

- The native test target builds only on Unix. Template changes can be checked through the native library instead:
  `expandScript` from `bin/VFM_MAIN_LIB.dll` (ctypes) with `MY_PATH` set to `src/templates` and
  `@{EnvModel.tpl}@********.include`, exactly as `generate_model` in
  [evaluate_location_state.py](evaluate_location_state.py) does. The 37 expectations of the six new tests in
  [our_sample_test.cpp](../gtest/our_sample_test.cpp) were checked this way with the same fixture scripts, and the
  C++ of the tests was syntax-checked against a minimal gtest shim with `cl /Zs`.
- A vfmacro snippet can be probed the same way: print lines such as `T1=@{ ... }@...` and keep the lines that match
  `^T\d=`. The library prints `OUT ... NOTE:` lines and `ERR ... ERROR:` lines, and failed expansions leave
  `#PARSING_ERROR#` in the text. Template generation of one 9x9 model takes about 8 s.
- Model diffs: strip `--` comments, collapse whitespace, split at `;` and compare multisets (`statements` in
  [evaluate_location_state.py](evaluate_location_state.py)). Byte sizes differ with comments; the keyword `ASSIGN` merges
  into the next statement, which produces a few spurious differences.
- Template pitfalls (star counts, string parameters, connector maps) are in the Implementation Notes of
  [LOCATION_STATE_EVALUATION.md](LOCATION_STATE_EVALUATION.md#implementation-notes-and-pitfalls).

### Scratch harness and tools (`tmp/t11bench`, not tracked)

- `bench.py` (from Dec 4): the closed-loop harness. It merges the central config with a task overlay, copies the
  templates and native binaries into an isolated trial folder (a junction to `external`), rewrites `morty.py` by AST
  to record every cycle, every query and every solver call, and runs `morty.py --press --live --num_runs 1` for a given
  number of steps. `mc_seconds` of a cycle is the sum of its query seconds; a query with a waypoint index is a shortcut
  probe, one without is a full query. It writes `metrics.json`, `summary.json`, the observation blocks (`inits/`) and the
  traces of the selected plans. Options: `--tag --seed --steps --deadline --set KEY=JSON`. Two instances started in the
  same second race on the shared `cfgsrc` folder (`PermissionError`); start them at least 25 s apart.
- `depth_profile.py` (Dec 4): per-depth timing of a captured query in one persistent session (`--extra` conjoins a
  further goal term such as `env.cnt >= 10`).
- Created for this work and still there: `gen_model.py` (generate the 9x9 model from any templates folder, with `--set`
  overrides), `cmp_models.py` (statement multiset diff), `make_variants.py` (all ablation variants above, chainable with
  `+`) and `ab_solve.py` (alternating-order timing of model variants on captured queries). The twelve observation
  blocks, the three package files the evaluator needs (`main.smv`, `planner.cpp_combined.k2`,
  `planner.cpp_combined.k2.smv`) and the expanded config are now tracked as the fixture
  [benchmarks/task_11_junction](benchmarks/task_11_junction/README.md), which is the default input of the evaluator:

  ```powershell
  python -m morty.evaluate_location_state --output tmp\location_state_comparison --replay
  ```
  A smoke check on one query of the fixture (`--queries morty\benchmarks\task_11_junction\queries\s111_c8.txt`) gave
  12.0 s for the original and 2.4 s for the compact model at the same depth 7, both replays accepted and the negative
  control rejected.
- Created and removed again: scripts for size breakdowns, SMT dump attempts, the plan trace summary, mirrors of the gtest
  fixtures, a vfmacro snippet evaluator and a first replay checker (superseded by the tracked evaluator).

### Other pitfalls

- [evaluate_smv_encodings.py](evaluate_smv_encodings.py) `read_trace` assumes the 12 lane bits of task 7; on a task-11
  model it produces `env.veh___609___.lane_b10 undefined`. The location-state evaluator has its own trace reader that
  uses the printed lane bits.
- `ab_solve.py` labels a query that has no counterexample within the bound as `ERR` because nuXmv prints no "is true"
  line in that case; that is how `nolane` showed up.
- Since `task_11.tpl.json` now enables the options, an "original model" baseline must switch them off explicitly
  (`bench.py --set COMPACT_LOCATION_STATE=false --set FINITE_LANE_COORDINATE=false`); otherwise the harness silently runs
  the compact model. The two 40-cycle baselines were first started without the overrides by mistake and restarted.
- `load_morty_config()` on the central config returns the settings of the selected task (task 7 at the time), so it has
  no `COMPACT_LOCATION_STATE` key; the harness merges the task-11 overlay itself.
- Closed-loop trials of the two models are not trajectory-identical, so only timing and the blind and crash counts
  can be compared.

## Caveats

- Ablation rounds are single repetitions under 2 to 7 parallel solver processes; only large effects are meaningful.
- Everything is the 9x9 configuration on one Windows machine; other vehicle boxes were exercised only in closed loop.
- The closed-loop runs are 40 cycles each (two original, three compact) on seeds 110 to 113.
- The earlier-session numbers were reported at the time, under other settings, and are not reproduced here.
