# Junction Model-Checking Optimization Discussion

## Handoff: Live collision zones, first witness

Started 2027-01-01 on Linux, continued on Windows. The older handoffs and the offline evaluation describe
the straight-only baseline, not the current overlay.

### Current state (read this first)

**With zones and the control fix, seeds 111-114 each complete 20 live cycles without a crash. No crash is open.**

| Done | Commit |
|---|---|
| Zones appended to the generated models by Python | `aab1068` |
| Unavoidable overspeed may enter a turn under full braking | `a3036fd` |
| A locked debug PDF no longer aborts a run | `ca11c9a` |
| Zones drawn in the simulation, planned boxes follow the curve; colors of overlapping zones blend | `5cf30aa`, `29923d9` |
| Slow, angled cars advance during a lane change (cause of the seed 114 crash) | `9bbc93b` |

**Configuration.** All closed-loop results below use the current settings: per-frame steering
(`UCD_STEER_EVERY_FRAME` true, `UCD_HEADING_ADAPTATION` 0) and the goal `abs_pos > 5`. `0f22ed7` changed them briefly
and was reverted to proceed in small steps.

**Cause of the seed 114 crash (cars 3 and 7, cycle 17): a control bug, not the plan.** The acceleration came from the
distance to the next plan point projected on the car's own heading. Car 3 stood at an angle, pointing away from its
target lane, so the progress along the road and the lateral offset canceled out (0.04-0.06 m instead of 0.63-0.68 m).
The formula reproduces its observed speeds to about 0.01 m/s in most cycles. Every plan from cycle 14 on let it clear
the lane within one step, but it stayed between the lanes, and car 7 closed in on a lane that never became free.
Slow cars without a lane change followed their plans exactly.

Fix: `distance_to_plan_point` in `morty_helper.py` measures along the road on straight sections and along the car's
heading in turns. Unit test: `test_slow_angled_car_still_advances_during_a_lane_change`.

**Confirmed in the closed loop** (`9bbc93b`, Windows, zones on, 20 cycles each): no crash, no cycle without a new plan,
no planned overlap over 0.1 m. Runs took 246-463 s. All other runs recorded below predate the fix.

| Seed | Lane changes | Mean position error | Mean speed error | Planned to move, barely did | Mean / p90 angle to road |
|---|---|---|---|---|---|
| 114 before (17 cycles, crash) | 55 | 0.40 m | 1.48 m/s | 3 | 16.9 / 36.7 deg |
| 114 | 58 | 0.26 m | 1.05 m/s | 0 | 14.0 / 25.8 deg |
| 111 | 63 | 0.17 m | 1.02 m/s | 0 | 14.4 / 20.6 deg |
| 112 | 50 | 0.24 m | 1.22 m/s | 0 | 13.4 / 23.0 deg |
| 113 | 52 | 0.28 m | 1.05 m/s | 0 | 13.8 / 26.3 deg |

Errors compare one planned step with the next observation, for steps with a lane change on a straight section.
Turning cars were observed at up to 19 units per step (9.5 m/s) in the turn, above the 8 m/s limit (seed 112, cycle 5).
Cars 0 (seed 114) and 1 (seed 113) were recycled after their turns without their exits being sampled.

`evaluate_turn_control.py` still has its own copy of the old distance measure.

Two gaps in the model are not fixed: it assumes a lane change of 2 m within one step even at walking speed, and its
rule against jumping over another car only checks a shared lane after the step, not before it.

**Volatility analysis.** From the logs of seeds 111-114 after the fix, 342 car steps on straight
sections:

- **Control doubles every speed change.** Planned: 1.14 m/s per cycle on average; driven: 2.18 m/s. The model moves a
  car by its *new* speed for the whole step (`next_abs_pos := abs_pos + next(v)`). The controller reaches that position
  with a constant acceleration, which requires the end speed `2 * v_planned - v_old`. This formula predicts the driven
  speed to 0.50 m/s on average; the driven speed misses the planned one by 1.09 m/s.
- **The plans themselves are restless.** 65% of the steps plan a lane move, and 63% of consecutive lane moves go back.
  46% of consecutive planned speed changes reverse. A new plan differs from the previous one by 1.11 m/s for the same
  moment. The goal only asks to reach the exits; nothing in it favors steady driving.

**Control part: tried in `c04f9d6`, smoother but unsafe, therefore reverted.** `FrameSteering.drive_at` changed to the
planned speed at up to 6 m/s^2 and held it. Same seeds, 20 cycles, zones on:

| | Before (`9bbc93b`) | With `c04f9d6` |
|---|---|---|
| Crashes | none in 4 seeds | 112 (cycle 9, cars 0 and 5), 113 (cycle 6, 4 and 7), 114 (cycle 16, 3 and 7) |
| Speed change per cycle, driven / planned | 2.21 / 1.14 m/s | 1.28 / 1.11 m/s |
| Mean speed error | 1.15 m/s | 0.47 m/s |
| Mean position error along / across the road | 0.38 / 0.17 m | 0.32 / 0.08 m |
| Cycles planned with the smallest length (5 m) | 0 of 80 | 15 of 51 |

- **The crashes come from plans without a margin, not from worse tracking.** `vehlen` is an index: 6, 7, 8, 9 mean 5, 9,
  12, 16 m (`VEHICLE_LENGTH`). The simulated cars are 5 m long, so the smallest size had no reserve. All three crashes
  happened on `vehlen=6`; the plans brought the real cars to gaps of 0.25-0.75 m, and errors of 0.2-0.6 m did the rest.
- After falling back to `vehlen=6`, those three runs never returned to a larger size: cars planned that close already
  violate the larger sizes. Why the fallback happens more often with this control is not established. A likely
  reason: a following car that brakes ends up further ahead than planned, whereas the old formula reached the planned
  position and overshot the braking, which gave additional distance.
- The old control hides this gap rather than closing it.

**Reserve for the smallest size (`a0f34ce`, in the configuration now).** The `VEHICLE_LENGTH` formula of task 11 gives 7, 9,
12 and 16 m instead of 5, 9, 12 and 16 m. Seeds 111-114, 20 cycles, zones on:

| Seed | Reserve, current control | Reserve and the control of `c04f9d6` |
|---|---|---|
| 111 | no crash | no crash |
| 112 | no crash | no crash (without the reserve: crash at cycle 9) |
| 113 | no crash | **crash at cycle 5, cars 4 and 7** |
| 114 | no crash | **no plan at cycle 13** (without the reserve: crash at cycle 16) |

The current control never used the smallest size in these runs, so its column does not test the reserve. The smoother
control stays out until the two model gaps below are closed. Neither is caused by the control; it only leads into them.

- **Gap A, seed 113: two straight cars cross within one step.** Car 4 (0 -> 1) goes from 34 to 57, car 7 (2 -> 3) from 67
  to 97. Both planned states are free, but with linear motion the real 5 m cars overlap by up to 0.5 m at 60-70% of the
  step. The crossing rule (`..._lanes_[kk]_overlapping`) and the turn zones only check the ends of a step.
  **Closed for straight crossings in the template; live check pending.** With `FACTORED_CROSSING_CHECKS`, the crossing is
  also checked at 1/3 and 2/3 of each step with linear motion (`..._first_at_1_of_3` and so on, `TRANS`). With a model
  length of at least 7 m, an overlap of real 5 m x 2 m cars cannot slip between the checks up to 20 m/s. A pair that
  already overlaps when observed is exempt. Test: `test_straight_cars_may_not_cross_within_a_step`. On saved queries, the
  fatal state of seed 113 has no plan anymore, those of seed 112 keep theirs, and solving takes about twice as long.
  The turn zones and straight crossings without the factored checks still only check the ends of a step.
  Running: `batch_arm.py crosscalm` (with the control of `c04f9d6`), then `batch_arm.py cross` (current control); logs
  `crosscalm_s*_zones.log` and `cross_s*_zones.log`.
- **Gap B, seed 114: wrong lane at the junction entry.** The plan put car 7 at 400, the last position of section 2, halfway
  between two lanes, and on the middle lane afterwards. It arrived at 1 on the connector instead. Connectors only know
  whole lanes, and the observation chose the outer lane (`lane_b0`), 57 units behind car 3, which is 11 m/s slower.
  From there, no trace is longer than 2 steps. With `lane_b1`, the size 6x9 has a full plan at depth 7; 8x9 has
  none on any lane. Idea: let the input mapping prefer the planned lane, or require a whole lane before the entry.

Logs: `reserve_s*_zones.log` and `both_s*_zones.log` in `E:/Bosch/vfm-zones-probe`; packages in `batch_both/`.

**Plan part: open, separate step.** For example fewer lane changes through `MIN_TIME_BETWEEN_LANECHANGES` (now 0).
This restricts the planner, so check that plans are still found.

**Agreed order of work**

1. Done: the seed 114 crash is explained and fixed.
2. Now: confirm gap A live and extend it to the turn zones, then close gap B, then retry the smoother control (`git cherry-pick -n c04f9d6`; conflicts only in this
   document). Plan part of the volatility afterwards.
3. Run new seeds (115 and up) with zones, and a few without for comparison. If cars get too close on a straight
   road, tighten the two model gaps above directly in `EnvModel_Behavior_Nonego.tpl`; test on a saved query first.
4. Move the zone rules into the template. Python then only computes the intervals before generation and passes them
   as parameters without whitespace, so nothing is appended afterwards and the native cache covers the zones.
   A C++ geometry function is only needed if the model must work without Python or for other junction shapes.

A marker for models that allow turns but have no zones was considered and declined for now.

**Keep in mind for later**

- The driven trajectories are very volatile and should become smoother. `0f22ed7` tried steering once per policy step
  with a heading adaptation of -0.5; its effect on safety was not measured. Look for a more direct solution first.
  The distance fix reduced the angle to the road a little, but not the speed changes: about 2.0 m/s per 0.5 s cycle
  before and 2.1-2.3 m/s after. See the volatility analysis above.
- A goal of `abs_pos > 12` keeps cars on their exit section a little longer before recycling. This is cosmetic.

### What runs now

- [Task 11](master_templates/task_11.tpl.json) fixes car 0 to 0 -> 3 and car 1 to 2 -> 1.
  Cars 2-7 go straight. The turn ban is gone; the minimum-speed invariant remains. Keep the 8 m/s
  turn limit and priority order unchanged for comparisons. Steering and goal: see the current state above.
- After native generation, [morty.py](morty.py) calls `install_junction_zones` for each task-11
  priority package before solving, except during dry replay. **Native generation alone does not
  install the zones.** Use the Python driver, not a standalone native package, for this experiment.
- [junction_zones.py](junction_zones.py) shares `zone_block` with the offline evaluator. It checks
  the generated location flags against the allowed sections, skips straight-only models and appends
  SMV to the package copy of `EnvModel.smv`. Each size gets its own geometry: K=4, integer grid,
  one-unit open-interval margin, connector and adjacent-section conflicts plus curved-lane spacing.
  nuXmv enforces `INVAR cnt = 0 | !...` at planned states, not the observation or between states.
- The native cached models stay untouched. `junction_zones_*.smv` files directly under `_CACHED_PATH`
  are keyed by expanded config, base SMV and generator/geometry/helper sources. A checksum mismatch
  stops generation; remove only the named bad entry and rerun. Reinstallation replaces the zone suffix.

### Evidence at the pause

- On `7a118d7`, `python3 -m unittest morty.test_live_mode` ran 157 tests, one skipped, no failures.
  The nuXmv regression starts in a c01/c21 overlap. Without zones it can stay there; with zones it
  cannot stay there at step 1, but can move apart. The installation test covers straight routes,
  inconsistent flags, repeat installation, cache reuse and changed vehicle dimensions.
- The isolated 12-cycle attempt used the integration on `6a0ba7b` before the subsequent merge.
  All 16 generated models contained exactly one zone header and the former collision pair's
  `INVAR cnt = 0 | !veh_2_and_veh_1_zone_c01_c21;`. The saved 8x9 witness had 12 states.
  Re-reading it with `read_trace` and `state_poses` confirmed all eight cars were present in all
  11 post-initial states. `witness_overlaps` found no penetration deeper than 0.1 m there.
- **The probe stopped before the first simulated step**, not because of a planner failure:
  its running copy looked up `veh___609___.on_straight_section` instead of
  `env.veh___609___.on_straight_section`. The restored [probe.py](../probe.py) completed one live
  cycle on seed 111 (priority index 1, 8x9, zero planned overlaps over 0.1 m, no crash). This checks
  the instrumentation, not the [unprotected cycle-7 crash](JUNCTION_TURNING_EVALUATION.md#route-aware-live-loop),
  tracking, recycling or live performance.
- **Windows re-check at `53acaef`, no code changes.** All five zone tests pass, including the nuXmv one.
  The full `python -m unittest morty.test_live_mode` run is not clean there: 157 tests, 1 failure,
  3 errors, 14 skipped, mostly because the native library was not found. The errors need
  symlink permission and `os.killpg`, which Windows lacks; the failure is not diagnosed:
  `test_recorded_cycle_frame_updates_real_video_buffer` (failure),
  `test_central_only_evaluation_snapshot_preserves_opt_out` and
  `test_evaluation_cleans_up_interrupted_and_timed_out_trials` (errors).
  `7a118d7` and `6a0ba7b` are not in that clone.
- **Closed-loop run at `92e7d55`, Windows, seed 111.** With `!UCD_STEPS_PER_RUN` at 12, all cycles completed.
  A second run with 40 stopped normally after cycle 19 (369 s, cached models): no crash flags, no blind
  steps, no planned overlap over 0.1 m. Cycle 7 is clear in both. Car 0 was seen on its exit, section 3, at
  cycle 15. Car 1 was on connector 2 -> 1 until cycle 8, then recycled; its exit was not sampled directly.
- **Cycle 20 diagnosed: car 0 approaches its turn 1 m/s too fast.** It is not the zones or the all-cars goal.
  At cycle 19 the plan puts car 0 at 366 with v=22 (2 units per step are 1 m/s); the simulator delivers 365
  with v=24. The connector starts after 400 and may only be entered at v <= 16 (8 m/s). Braking by 3 per step
  gives 21, 18, so every trace ends after step 1, for any goal. All 16 sizes returned no plan live.
  On the 6x6 query, car 0 alone reproduces this and freeing it removes it; v=22 works, v=23 does not.
  With v=22 the full goal has a plan at depth 9 (6x6, 8x9) or 12 (9x9). On 9x9 with v=24, raising
  only car 0's limit to 18 gives one at depth 10.
  Rule: `EnvModel_Behavior_Nonego.tpl`, "An observed overspeed on a connector must decrease". It tolerates
  overspeed on the connector, but not on entry. Plans may use the last feasible braking point, without margin.
  For 8x9 and 9x9, `main_live.smv` can hold stale INIT values; take them from `main.smv` when replaying.
- **Fixed in `a3036fd`: unavoidable overspeed may enter a turn.** A connector may be entered above its limit only
  if the car has braked fully at every step since the observed state (`only_full_braking_*` flag), so plans
  cannot accelerate first and then brake. Overspeed in the turn must still decrease. With the rule patched into the
  saved cycle-20 queries, all 16 sizes find the full goal at depth 9-12 in 6-17 s.
- **Live rerun, seed 111, 40 cycles (1033 s, Windows):** all completed; no crash flags, blind steps or planned
  overlaps over 0.1 m. Car 1 was seen on exit 1 at cycles 8 and 26, car 0 on exit 3 at cycle 12; both started a
  further turn. Car 0 was never observed above 8 m/s in its turn; car 1's speed was not logged. The new plans
  took another course, so this run did not necessarily exercise the new rule.
- **Seeds 112-114, 20 cycles, with and without zones (Windows, sequential, rule from `a3036fd` in both).** No blind steps.

  | Seed | With zones | Without zones |
  |---|---|---|
  | 112 | 20 cycles, no crash | crash at cycle 6, cars 0 and 5 |
  | 113 | 20 cycles, no crash | crash at cycle 7, cars 1 and 2 |
  | 114 | crash at cycle 17, cars 3 and 7 | crash at cycle 4, cars 1 and 7 |

  With zones, no plan had overlaps over 0.1 m; without, every plan did (6-33 per plan). Each no-zone crash
  involves a turning car. With zones, turning cars were observed at up to 17 units per step (8.5 m/s) in the turn.
  Car 1 (seed 112) was recycled without its exit being sampled; car 0 (seed 114) had just entered its turn.
- **The seed 114 crash is not a turn conflict.** Cars 3 and 7 both go straight and are on approach section 2.
  Car 3 stands at 335 between two lanes (`lane_b1` and `lane_b2`); car 7 is at 325 in `lane_b2` with v=27. The plan
  lets car 7 pass to 349 within one step. This pair has no zones. See the current state above for the cause.

### How to run an experiment

1. Use an isolated worktree: `git worktree add --detach <folder> HEAD`, then copy `bin` and `external/win32` into it
   (Linux: the native library and `external/linux64`). Morty refuses to start if `examples/exp*` output folders exist;
   move them away between runs. Changed templates invalidate the native model cache automatically.
2. In that worktree's [root template](envmodel_config.tpl.json) set `!UCD_START_SEED` and `!UCD_STEPS_PER_RUN`.
   Keep `!UCD_MIN_ITERATIONS` at 0, otherwise a run that ends early continues with the next seed.
3. Run `python -u probe.py` from the worktree root. `NOZONES=1` in the environment skips the zones for comparison.
   Run sequentially: parallel solvers distort the timings. 20 cycles take 7-12 minutes with zones on this machine.
4. Each `PROBE` line is JSON: `seed`, one-based `cycle`, `selected` priority (`null`: no new plan), `config`,
   `overlaps_after_init` (planned overlaps over 0.1 m), `cars` (cars 0 and 1 as observed: section, from, to, position, v),
   `all` (per planned state 0-3 and car: section, position, v, lane coordinate), `plan0` (car 0 only),
   `world` (after the step: x, y, heading, speed, length, width) and `crashed`.
   4 units are 1 m; 2 units per step are 1 m/s. Lane coordinates count half lanes.
5. To replay a saved query, take the INIT lines from `main.smv`; `main_live.smv` can hold stale ones.

On this machine, `E:/Bosch/vfm-zones-probe` holds such a worktree with the logs and saved packages (`batch/`,
`s114_replay.log`). It is not needed to continue. It uses the same steering and goal as the current configuration.

## Handoff: Route-aware Live Loop

Status from this conversation, December 22, 2026. It continues the handoff below.

The places that assumed the straight routes now follow a route that `NONEGO_ALLOWED_SECTIONS` fixes per car (a car listed with its source and one exit has that route, with both exits either). The template no longer mirrors the lane of the turn connector lengths: the native function measures the lanes with the y axis pointing up, highway-env draws them with the y axis pointing down, and only task 11 has fixed connectors. The native input mapping considers only the seclets of a car's allowed sections instead of skipping the turn connectors by id, and measures a position on a curved connector along the car's own lane. The recycling detects a car on any of its exits (`junction_exits`), so a car that turned is recycled. The goal accepts either exit, which with the allowed sections is each car's own exit (same plans on the fixture). The overlay still keeps every car straight, and a live run reproduces the run before these changes up to its crash. The native tests ran on Linux for the first time (75 of 76 pass; `nuXmvTests.basicRun` needs a special working directory). With a fixed turn route for cars 0 and 1 and the turn ban removed, but no zones, the live loop mapped and drove both turns without a blind step until a car at the end of its turn collided with a straight car, which the plan had already overlapped. Details: [Route-aware Live Loop](JUNCTION_TURNING_EVALUATION.md#route-aware-live-loop).

**Open before continuing:** the zones in the generated models (per vehicle-size configuration, for the cars whose turn connectors are alive, with the spacing bands), after which the turn ban of `UCD_ADDONS` can go for those cars, and then a closed-loop run with fixed turn routes. Still open from the handoff below: the lane changes at walking speed, the turn speed, a goal that does not wait for the slowest turning car, and a route policy.

```bash
python3 -m unittest morty.test_live_mode -k junction_model_connector -k junction_exits -k cars_that_turned -k junction_geometry -k turn_evaluator
```

## Handoff: Controller and Turn Speed

Status from this conversation, December 21, 2026. It continues the turning handoff below.

A review of the turning evaluation found two things missing from its list of remaining work. The controller in morty.py measured the plan points in the frame of each car's start section, so a car could not follow a turn (following the witnesses' plans it ended up to 39 m off them). And the model allows 20 m/s on the turns, which the live loop cannot track because the steering is held for 0.5 s. Task-11 cars now steer in their own frame (unchanged on the straight routes), and the new template parameter `UCD_JUNCTION_TURN_MAX_SPEED` limits the speed on the turn connectors (default 20 m/s; the task-11 overlay sets 8 m/s, which changes no model while its add-on forbids the turns). At 6 or 8 m/s the turns are tracked as well as straight driving, but the plans get 2.4 to 7 steps deeper. Over the queries with a plan, the variants then take 3.1x to 6.7x (8 m/s) or 4.0x to 12.2x (6 m/s) the time of the straight model, against 2.0x to 3.1x at 20 m/s, with two timeouts at 6 m/s. The final matrix repeated on Linux gave identical outcomes. Details are in [Controller and Turn Speed](JUNCTION_TURNING_EVALUATION.md#controller-and-turn-speed) (rounds R16 and R17).

Then the steering became per-frame: with the opt-in `UCD_STEER_EVERY_FRAME` (false in the central config, true for task 11) every car recomputes its steering at each of the 30 simulation frames of a policy step, aimed at its next plan point (`FrameSteering` in morty_helper.py). Offline the lateral error on the turns drops from about 1 m to 0.2 m (p90), and even 20 m/s turns are tracked within 0.5 m. It needs `UCD_HEADING_ADAPTATION: 0` (task 11 sets it; the central value stays -0.5 but is no longer final), because the input mapping's lateral extrapolation otherwise moves cars that reach their plan points into the next lane. In closed loop, four seeds per setup crashed once each (held steering at a crossing, per-frame steering when a car followed lane changes at walking speed), which does not tell the two apart. Details: [Steering at every frame](JUNCTION_TURNING_EVALUATION.md#steering-at-every-frame).

**Open before continuing:** whether the deeper plans need attention first, for example a goal that does not wait for the slowest turning car. The overlay uses 8 m/s (both limits are tracked alike, 6 m/s costs about twice as much and timed out twice); since the steering no longer limits the turn speed, a higher one is a question of realism and cost. The lane changes that task 11 allows in every step at walking speed (`MIN_TIME_BETWEEN_LANECHANGES` 0) caused the per-frame crash and could be restricted. Otherwise the remaining steps are unchanged: a route policy that assigns turns early enough to slow down, the lane mirror of the turn lengths in the template, zone generation, route-aware observation mapping and recycling, and a closed-loop run.

```bash
python3 -m unittest morty.test_live_mode -k turn_control -k own_control_state -k turn_evaluator -k junction_turn_speed -k frame_steering
```

## Handoff: Turning (Offline Evaluation)

Status from this conversation, December 18, 2026. It continues the second handoff below and changes no template, overlay or native code: nothing about turning is enabled.

The question was whether the odd cars (section 2, from the north) could also turn left and the even cars (section 0, from the west) turn right, with a bounding-box collision encoding and without much overhead. Everything is in [JUNCTION_TURNING_EVALUATION.md](JUNCTION_TURNING_EVALUATION.md) (14 measurement rounds, the final matrix, the limits) and was measured on the committed fixture [benchmarks/task_11_junction](benchmarks/task_11_junction/README.md) with the new tools [junction_conflict_geometry.py](junction_conflict_geometry.py) and [evaluate_turn_encodings.py](evaluate_turn_encodings.py).

**Result:** axis-aligned boxes in the (position, position) plane of two seclets, generated from the real connector curves, cover every overlapping integer position pair of every seclet pair (exhaustively checked), and 90 witnesses (64 distinct query and zone-configuration combinations) from models with them, each with turning cars, contain no vehicle boxes that overlap by more than 0.1 m, while the same models without them overlap in 30 of 32 witnesses. The overhead is not negligible: with the routes of the cars fixed per query a solve takes 1.7x to 2.8x the model-checking time of the shipped straight model (median 2.2x per plan), which gives back a part of the 5.7x of the second optimization. Letting the solver choose the route of every car is much worse (3.7x with nobody turning, at least 7.3x with zones). The practical design is therefore one model per query in which the approaching cars either turn or go straight, as decided outside; "no plan" then only means that this assignment has no plan, so a policy would try the next one (a no-plan answer is cheap, 4 to 9 s).

**Findings that are not about the boxes:** (1) the existing straight-through rules flag only 71.8% of the overlapping box positions; the rest is every pair that involves a turn connector. (2) The template passes the lane index unmirrored to the native arclength function, so the model's connector length on lane k of a turn is the drawn length of lane 2 - k (c03: 116, 92, 68 against 67.6, 92.2, 116.8 units); this is invisible for the straight connectors and has to be fixed before any turn is modelled. (3) The same-seclet spacing rule (one vehicle length) is exact on straight seclets but leaks up to 0.29 m on the tight turns, which needs a spacing band. (4) The native observation mapping skips the turn connectors by hard-coded ids and maps a connector position to the arclength of the centre line, which is off by up to 6 m on the outer lanes of a turn; the Python recycling and the task goal assume the straight exits. (5) The model checks collisions at step boundaries only: all 12 witnesses of the shipped model contain overlaps in the middle of a step, which is an existing limitation, not a property of the zones.

**Remaining work, in dependency order:** a policy for who turns and the goal for turning cars; fix the turn connector lengths in the template; generate the zones during model generation (per vehicle size and route assignment, with the spacing bands); make the native observation mapping and the Python recycling route-aware; then a closed-loop evaluation. Not tried: other vehicle sizes (the zones of the 9x9 vehicle cover the smaller ones), more cars, a turn speed limit, the ego vehicle. Do not repeat the dead ends: zones on a model in which all cars may choose (time out), one lane-independent box per seclet pair (6 of 6 timeouts), a frozen per-car route variable (4.6x), rewriting the same-seclet relation with location flags (1.06x), and boxes sampled on a 2-unit grid with margin 0 (unsound).

Reproduction and the Python checks are listed in the evaluation document; the quick check is:

```bash
python3 -m unittest morty.test_live_mode -k junction_geometry -k junction_zone -k junction_witness -k turn_evaluator
```

## Handoff: Second Optimization

Status from this conversation, December 17, 2026. It continues the first handoff below; the original discussion stays historical.

The second step is an optional **compact road-location state** in [EnvModel_Behavior_Nonego.tpl](../src/templates/EnvModel_Behavior_Nonego.tpl), enabled in the task-11 overlay. It was chosen from profiling and ablations of the eight-car model, not from the earlier estimates: the first satisfiable depth costs about 82% of a full replan, about 95% of the solve time goes into interactions between cars, the already factored crossing checks account for only about 5% of it, and no single cheap encoding tweak was worth more than 1.2x while their combination was worth 4-7x.

`COMPACT_LOCATION_STATE` makes every location flag that no car can use a constant 0 (no variable, rules or constraints), `NONEGO_ALLOWED_SECTIONS` lists the sections each car can occupy (task 11: even cars 0 and 1, odd cars 2 and 3), pairs of cars without a common section are never on the same seclet, and `FINITE_LANE_COORDINATE` declares the lane coordinate finite. The eight-car model shrinks from 4,377 to 2,985 statements and its location flag variables from 128 to 24. This is the "prune pairs / compact road-location state" item that the first handoff listed as remaining. Of the three candidates in the original discussion below, the junction-model simplification (factored crossings, then pruning of pairs that cannot share a seclet by constant folding), the compact road-location state and, in an earlier session (December 4), junction-aware shortcuts are now implemented; turn support and an AABB collision encoding were left open here and are evaluated offline in the handoff above (not enabled).

**Validation and performance:** on twelve matched queries (eight cars, bound 40, persistent sessions, idle machine) the total solve time fell from 474.8 s to 82.7 s (5.7x, per query 3.8-8.8x) at identical first witness depths, and all 24 witness replays in both directions were accepted by the other model. On 40-cycle closed-loop runs (three compact, two original) the MC time fell about 6x (total 2,030 s to 337 s for seed 110 and 1,484 s to 260 s for seed 113, median 45.4 s to 8.1 s and 34.0 s to 5.8 s) with no blind and no crashed steps. With the options at their defaults the generated model of every task overlay has the same statements as before. These are offline fixed queries and a handful of closed-loop runs, not a whole-model equivalence proof: the trajectories of the two models diverge after the first cycle, and the six new native tests have not been run on Linux.

**Use:** the options default to `false`; [task_11.tpl.json](master_templates/task_11.tpl.json) enables them. Set `COMPACT_LOCATION_STATE` and `FINITE_LANE_COORDINATE` to `false` there and regenerate to restore the previous model. The central configuration currently selects task 7, so nothing changes until task 11 is selected. No native rebuild is needed.

**Remaining work:** run the native tests on Linux and add held-out closed-loop runs, other vehicle sizes and more cars before treating the change as settled. Turns need the allowed sections, the add-on that forbids turning and the hard-coded turn skip in the native observation mapping revisited together (the offline evaluation in the handoff above lists what else they need). A median of 6 to 8 s per cycle is still far from the 100 ms target. Candidates for the next step, none implemented and ranked by evidence in [JUNCTION_MC_PROFILE_AND_ABLATIONS.md](JUNCTION_MC_PROFILE_AND_ABLATIONS.md#next-step-candidates): (1) re-profile the compact model, because the satisfiable depth is still 78% of its first query and nothing has been ablated on it; (2) revisit the shortcut and recycling policy now that full queries are about 6 s, since full queries are 90-97% of the MC time and the shortcut hits in only 3-5 of 40 cycles with shifts at 0 and one-car-at-a-time recycling; (3) try other nuXmv BMC algorithms and MathSAT options, which were never benchmarked. Exact reformulations of the same-route logic look unpromising (about 1.2x at best). Do not repeat the dead ends listed there: redundant invariants, finite velocity or position types (more than 6x slower), forcing a longer plan, and relaxations that drop the ordering rule.

All measurements behind this step, including every ablation and negative result, the per-depth profile, the model anatomy, the shortcut economics and the earlier-session context, are in [JUNCTION_MC_PROFILE_AND_ABLATIONS.md](JUNCTION_MC_PROFILE_AND_ABLATIONS.md). For the optimization itself, its validation, the template and native-code notes and reproduction commands, see [LOCATION_STATE_EVALUATION.md](LOCATION_STATE_EVALUATION.md) and [evaluate_location_state.py](evaluate_location_state.py). The Python checks for this step run with the command below; six other tests in that module (evaluation snapshot, interrupted-trial cleanup, junction recycling positions, video buffer) already failed on Windows before this change.

```bash
python3 -m unittest morty.test_live_mode -k allowed_sections -k location_state
```

## Handoff: First Optimization

Status from this conversation, November 28, 2026. The original discussion below is historical; its estimates are not all implemented results.

The first step was implemented as an optional **factored perpendicular-crossing encoding** in [EnvModel_Behavior_Nonego.tpl](../src/templates/EnvModel_Behavior_Nonego.tpl). It shares per-car crossing-zone predicates across ordered vehicle pairs and combines lane cases into one collision predicate per pair. It applies to fixed straight route pairs passing the existing perpendicular test, without assuming task 11 or fixed per-car routes; oblique crossings retain the original encoding.

All ordered pairs, including self-pairs, remain. Existing lane eligibility, scaled geometry, strict inequalities and the `cnt = 0` collision exemption are preserved. In the measured eight-car, three-lane model, the crossing block decreased from 1,600 to 464 definitions and from about 704 KB to 223 KB. The earlier 400- and 16-definition figures below were proposals based on additional assumptions, not what was implemented.

An initial bug referenced missing predicates for excluded lane combinations. It was fixed by emitting `FALSE` predicates for those cases at the original geometry decision, avoiding a second eligibility lookup.

**Validation and performance:** three native regression tests passed; the evaluator compared collision conjunctions across several lane counts and scaling settings, including excluded lanes and oblique fallback. A nuXmv miter found no difference in the filtered fixture for arbitrary stations, route flags and legal lane positions. On three matched task-11 queries with persistent sessions and bound 50, median times decreased from 12.67 to 7.01 s, 86.68 to 62.74 s, and 8.22 to 6.30 s. Outcomes and first witness depths matched; successful witnesses were replayed in both directions. These are small offline samples, not a whole-model equivalence proof or a closed-loop performance guarantee. The user also tried the option and reported that it looked good; no quantitative closed-loop results were recorded here.

**Use:** `FACTORED_CROSSING_CHECKS` defaults to `false` in the template. Set it to `true` under `#TEMPLATE` in [envmodel_config.tpl.json](envmodel_config.tpl.json) and regenerate models; set it to `false` and regenerate to use the original encoding. No native rebuild is needed for the template change. Check the active configuration rather than assuming which option is currently selected.

**Remaining work:** the change does not enable turns or add between-step collision protection; pair pruning and compact road-location state followed in the second optimization above. Before making it the default, validate held-out changing-observation and closed-loop runs, including blind/crash rates and clearance; equivalent encodings can select different witnesses. The longer-term comparison should include original and factored no-turn encodings, then an AABB encoding with and without turns. Turn support first needs collision coverage for turns, crossings, merges and seclet boundaries, plus compatible input mapping and between-step protection; removing the no-turn constraints alone is insufficient. Compare runtime alongside feasibility and safety outcomes before choosing the most efficient acceptable variant.

For detailed results, caveats and reproduction commands, see [CROSSING_ENCODING_EVALUATION.md](CROSSING_ENCODING_EVALUATION.md) and [evaluate_crossing_encodings.py](evaluate_crossing_encodings.py). The focused checks can be rerun with:

```bash
python3 -m morty.evaluate_crossing_encodings --self-test
```

## Original Discussion

Conversation from November 27-28, 2026; the answers below reflect the understanding at the time.

## User

How could we make the model checking runs for task 11/UCD faster? Are there any specific optimizations which we could use just for this very use case?

## GitHub Copilot

I'd start with a **task-11-specific model encoding**, then repair shortcuts. Both target work repeated on nearly every cycle.

The active setup already uses priority selection, persistent nuXmv sessions and the compact encoding, but replans with eight cars and bound 50. In the latest ten-run results, priority 0 was selected in 340 of 376 recorded cycles; three cycles were blind. The runtime PDFs do not provide reliable per-query timings for selective planning, so these counts do not establish where the time went.

**Best candidates**

1. **Simplify the junction model.** The generated model has 1,600 crossing-overlap definitions: 25 lane-position pairs for each of 64 ordered car pairs. The fixed geometry and straight-through routes permit factoring lane-dependent crossing positions and eliminating impossible pairs. The 200 self-pair definitions are an immediately testable simplification; pruning further by car route requires proving observations and recycling respect that assignment. Preserve all collision constraints, including any desired between-step protection. See [EnvModel_Behavior_Nonego.tpl](../src/templates/EnvModel_Behavior_Nonego.tpl#L364).

2. **Compact road-location state.** Each car has section/connector variables plus 16 auxiliary location variables; the current fixed junction only needs two straight routes. A specialized route-progress representation could eliminate many impossible connectors and their transition cases. This is a larger change: preserve boundary behavior, observations and trace consumers, and check equivalence against the existing model.

3. **Make shortcuts junction-aware.** They are currently disabled, and [TODO.txt](TODO.txt) says they do not work for task 11. Saved waypoints include position, speed and lane, but not section or connector identity ([interactive_testing.cpp](../src/interactive_testing.cpp#L2303)). Include location identity and reconstruct the tail in the correct road frames; validate stitching and invalidate plans on recycling. Once correct, short bounded probes could avoid many full replans, but their benefit is unmeasured for task 11.

**Practical next step:** capture representative archived task-11 queries, including crossings and failed priorities, then benchmark each encoding against identical observations and goals. Compare feasibility, witness depth and replayed trajectories, followed by closed-loop crash and blind rates. The task-7 6.7x result is encouraging but is **not** a task-11 speedup estimate.

For faster exploratory runs today, `--live` removes diagnostics, but cannot be combined with your video or detailed-archive flags. I would retain all 16 fallbacks and bound 50 until task-11 evidence supports changing them; reducing either changes planning behavior. No files were changed or new benchmarks run.

## User

For candidate 1, what do you mean by "recycling respect that assignment"?

## GitHub Copilot

I meant that each vehicle's route assignment must remain true after it is teleported back for another crossing.

In [recycle_junction_vehicles](morty_helper.py#L198), even-indexed cars are recycled to section 0 and odd-indexed cars to section 2. That suggests even cars follow 0 -> 1 and odd cars follow 2 -> 3.

Before removing collision checks based on that assumption, we'd need to verify that the **observed model input and every allowed model transition** also keep each car on its assigned route. Recycling is one part of that guarantee; the input mapping and model rules matter too. Otherwise, a valid modeled state could lose a needed collision check.

## User

how many definitions could we get rid of, in the best case?

## GitHub Copilot

With eight cars, assuming four are permanently on each straight-through route:

- **Prune impossible car pairs:** 1,600 -> 400 definitions, eliminating **1,200 (75%)**. That leaves 4 x 4 crossing pairs, each with 25 lane combinations.
- **Also factor the lane combinations:** potentially 400 -> 16 crossing definitions, one per crossing pair: **1,584 fewer (99%)** overall. This would introduce some shared lane-dependent expressions, so it does not mean 99% less solver work.

Both estimates depend on preserving the current collision semantics; the first also depends on validating the route-assignment assumption.

## User

would this necessarily mean "task 11"-specific optimizations on MC side? I'd hope for a weaker assumption, such as: If the crossing is between two uni-directional straight seclet sequences which intersect perpendicularly, and the cars don't turn...?

## GitHub Copilot

No, this need not be task-11-specific. The optimization could apply to any fixed geometry with two perpendicular, unidirectional straight routes and no turns between them.

There are two distinct opportunities:

- **Factor lane combinations:** use the crossing geometry to share lane-dependent calculations. This does not require assigning cars to routes permanently.
- **Prune car pairs:** additionally prove from each car's observed location and allowed transitions that it cannot switch routes during the planning horizon. "Cars don't turn" alone doesn't identify which route each car occupies.

For the current eight-car setup, the 1,600-to-400 estimate assumes four cars are proven to remain on each route. If that cannot be established, the generic factored encoding can still retain checks for all potentially crossing pairs. Recycling happens outside the model, so the route proof must be re-established after a new observation.

## User

What would change if we did allow cars to turn, i.e. 0->3, 2->1? Collision checks become more complicated, but we could still use axis-aligned bounding boxes as approximation.

## GitHub Copilot

Yes. Turning removes the simple assumption that each car stays on one straight route, but the optimization can still be geometry-driven rather than task-specific.

- **Pair pruning becomes dynamic.** A car approaching on section 0 might exit on 1 or 3, so we can only omit a pair if their *reachable* paths cannot conflict within the bound.
- **Collision checks need position and orientation along turns.** A world-axis-aligned bounding box can conservatively enclose the rotated vehicle at each point on the connector. Precomputed, conservative piecewise bounds could keep the solver's arithmetic manageable, at the cost of false collision reports.
- **Merges matter too.** Cars taking different routes may enter the same outgoing section, so checks must cover turns, straight crossings and merges, including vehicle footprints spanning seclet boundaries.
- **Between-step motion still matters.** AABBs checked only at discrete states can miss collisions between states. Conservative swept bounds are needed to cover the full step.

The likely tradeoff is a simpler, more general collision encoding versus conservatism: oversized boxes may block valid plans, especially in a tight junction. Whether it is faster than the current specialized crossing checks would need benchmarking.

## User

But you'd say it's possible that it could even become faster, rather then slower?

## GitHub Copilot

Yes, it's possible. A compact, precomputed AABB encoding could be faster than the current 1,600 crossing definitions, even with turns enabled.

But turns add possible routes and collision cases, while conservative boxes can make finding a valid plan harder. The net effect depends on the encoding and scenario, so I'd treat a speedup as a plausible hypothesis to benchmark, not an expectation.
