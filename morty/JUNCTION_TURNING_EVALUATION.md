# Turning at the Task-11 Junction: Bounding-Box Collision Zones

**2027-01-01 update:** The straight-only overlay described below is historical. Task 11 now enables
two fixed turns with Python-generated SMV zones. See the [live integration handoff](JUNCTION_MC_OPTIMIZATION_DISCUSSION.md#handoff-live-collision-zones-first-witness)
for the first witness and outstanding closed-loop check.

Date: 2026-12-18. Windows, AMD Ryzen 5 5600X (6 cores), bundled nuXmv 2.1.0 (`external/win32`), existing native
library. The experiments are offline: no template, task overlay, native code or Python planner code was changed to
make cars turn. Everything below was measured on the fixture
[benchmarks/task_11_junction](benchmarks/task_11_junction/README.md) (twelve observation blocks of two live eight-car
runs, 9x9 vehicle box of 16 x 3.58 m, bound 40). The controller and turn-speed results of
[Controller and Turn Speed](#controller-and-turn-speed) are from 2026-12-21, measured on Linux. The changes of
[Route-aware Live Loop](#route-aware-live-loop) (2026-12-22, Linux) prepare the template, the input mapping, the goal
and the recycling for turns; the cars still drive straight.

## Status

The question was whether the cars of the junction could also turn (the even cars, section 0 from the west, may turn
right onto section 3; the odd cars, section 2 from the north, may turn left onto section 1) and whether a bounding-box
collision encoding could do that without much overhead.

- **Bounding boxes work.** Axis-aligned boxes in the (position, position) plane of two seclets, generated from the
  real connector curves and vehicle box, cover every overlapping integer position pair of every pair of seclets
  (checked exhaustively). In rounds R11 to R14 the zone variants produced 90 witnesses, every one with at least one
  turning car, and none contains two vehicle boxes that overlap by more than 0.1 m at any state (nor do the 126 of R16
  and R17). (64 distinct
  combinations of query and zone configuration: R12 repeats 26 of the 44 plans of R11, and R13 and R14 add finer zones
  on queries that R11 already contains, so these are not 90 independent observations.) The same static models without
  zones produced overlapping boxes (deeper than 0.3 m) in 30 of 32 witnesses (round R8); a smoke run of the tracked
  evaluator measured up to 3.58 m, a full box width.
- **At 20 m/s on the turns the overhead is about 2x.** With the routes of the approaching cars fixed per query ("static
  route specialization"), a query takes 1.7x to 2.8x the model-checking time of the shipped all-straight compact model
  on the same observation (two cars may turn: 1.8x to 2.1x; all approaching cars turn: 1.7x to 2.1x; four cars:
  2.8x). Per plan the ratio ranges from 0.8x to 5.3x (median 2.2x). This gives back a part of the 5.7x that the
  [compact location state](LOCATION_STATE_EVALUATION.md) gained, not all of it. The live loop cannot drive turns at
  that speed, though (next two points).
- **The live controller could not drive a turn; task-11 cars now steer in their own frame and at every frame.**
  morty.py measured the plan points in the frame of each car's start section, so after a turn a car saw no progress
  along that axis: following the witnesses' plans it ended up to 39 m off them (8.3 m at p90, straight driving 1.4 m).
  In its own frame the turns are tracked about as well as straight driving, and the straight routes are driven as
  before. Recomputing the steering at every simulation frame towards the next plan point (`UCD_STEER_EVERY_FRAME`)
  then cuts the lateral error on the turns from about 1 m to 0.2 m (p90).
- **A turn speed the car can follow is the real cost.** At the connector limit of 20 m/s that the witnesses use, the
  own-frame controller with the steering held for a policy step still ends up 2 to 3.5 m beside the plan. With a
  speed limit of 8 or 6 m/s on the turns (new
  template parameter `UCD_JUNCTION_TURN_MAX_SPEED`) the turns are tracked like straight driving, but the plans get 2.4
  to 7 steps deeper: over the queries with a plan, the five variants take 3.1x to 6.7x (8 m/s) or 4.0x to 12.2x
  (6 m/s) the time of the straight model (per plan median 2.9x and 5.1x), with two timeouts of 300 s at 6 m/s. The
  task-11 overlay uses 8 m/s. Steering at every frame tracks even 20 m/s within 0.5 m, so the turn speed is now a
  choice between model-checking cost and realism.
- **Letting the solver choose the route of every car is too expensive.** Capability alone (nobody turns in the plan)
  costs 1.7x for two cars, 2.8x for four and 3.7x for eight, and with zones and a goal that makes four cars turn the
  eight-car choice model took at least 7.3x with a timeout in one of six queries. The practical form is one model
  per query in which the cars that stand on their approach section either turn or go straight, as decided from
  outside. The consequence is that "no plan" only means that this assignment of routes has no plan.
- **Three existing facts had to change before turning can run in the live loop, and have (2026-12-22)**, none of
  which the bounding boxes touch: the template computed the connector length of lane k as the length of lane 2 - k of
  the drawn curve, the native observation mapping skipped the turn connectors by hard-coded ids and measured the
  position on the centre line, and the Python recycling and goal code assumed the straight routes. All three now
  follow the route that `NONEGO_ALLOWED_SECTIONS` fixes per car; see [Route-aware Live Loop](#route-aware-live-loop).
- **Turning is not enabled.** The new files are the benchmark fixture, the evaluator
  [evaluate_turn_encodings.py](evaluate_turn_encodings.py), the geometry tool
  [junction_conflict_geometry.py](junction_conflict_geometry.py), the controller bench
  [evaluate_turn_control.py](evaluate_turn_control.py), the raw results
  [turning_rounds.json](benchmarks/task_11_junction/turning_rounds.json) (all 17 rounds) and tests in
  `morty/test_live_mode.py`. The task-11 overlay still forbids the turn connectors and lists the straight routes;
  it sets `UCD_JUNCTION_TURN_MAX_SPEED` to 8 m/s, which changes no model as long as the turns are forbidden. The
  changes to the live loop are the controller of task-11 cars (own frame, steering at every frame) and the
  route-aware pieces above. What is missing is the zone generation for the live models.

Limits of this evidence: twelve observations of one configuration, one repetition per query, offline solves only (no
closed loop; the turns were driven only by the offline controller bench), eight cars, the ego vehicle not considered,
and a geometry implementation that the zones and the witness check share. See
[Limitations and Open Items](#limitations-and-open-items).

## The Junction

Task 11 has four sections of 100 m, 3 lanes of 4 m (lane coordinate 0 to 4 on sections, half lanes included), 4 model
units per metre, and four connectors. The model calls a section or connector a *seclet*.

| Seclet | Geometry (m, world coordinates of the template) | Used by |
|---|---|---|
| s0 | from (0, 0) to (100, 0), angle 0 | even cars (approach) |
| s1 | from (130, 0) to (230, 0), angle 0 | even cars straight, odd cars turning (exit) |
| s2 | from (115, -115) to (115, -15), angle 90 | odd cars (approach) |
| s3 | from (115, 15) to (115, 115), angle 90 | odd cars straight, even cars turning (exit) |
| c01 | straight, 30 m (120 units) on every lane | even cars straight |
| c23 | straight, 30 m (120 units) on every lane | odd cars straight |
| c03 | quarter turn s0 to s3; 67.6, 92.2, 116.8 units on lanes 0, 1, 2 of the drawn curve | even cars turning |
| c21 | quarter turn s2 to s1; 116.8, 92.2, 67.6 units on lanes 0, 1, 2 | odd cars turning |

The straight connectors c01 and c23 cross at (115, 0). The turn c03 diverges from c01 and merges into the exit of c23
(s3); c21 diverges from c23 and merges into the exit of c01 (s1); the two turns touch only marginally (83 overlapping
combinations of lane and positions). A turning even car therefore shares s3 with the straight odd cars, and a turning
odd car shares s1 with the straight even cars: pairs of cars of different parity can share a seclet, which the compact
model eliminated for the straight routes.

The twelve observations place 96 cars: 67 on their approach section, 25 on a straight connector (10 on c01, 15 on c23),
4 on an exit section, none on a turn connector (the live runs could not turn). The number of approaching cars per
query is 8, 8, 7, 8, 8, 6, 5, 5, 3, 4, 3, 2 (s110 c0 to c2, then s111 c0 to c8). A car that already left the approach
section keeps its observed route; only approaching cars can be assigned a turn.

## What the Existing Model Does Not Cover

Everything in this section is computed by [junction_conflict_geometry.py](junction_conflict_geometry.py) from the real
connector curves, without a model checker. The tool places the vehicle box (16 x 3.58 m, centred on the lane curve,
heading along the tangent) exactly as the simulation places a car (`future_point_world_coords` in
[morty_helper.py](morty_helper.py)) for every seclet pair, lane pair and integer position, and applies a
separating-axis test. A (lane pair, position pair) combination is an overlap if the boxes penetrate by more than one
micrometre (touching boxes show about 1e-12 m of float noise).

### 1. The straight-through rules miss every turn conflict

The model's collision logic for a seclet pair is: same seclet (cars closer than one vehicle length on laterally
overlapping lanes), same route (station difference along a straight route), and the factored perpendicular crossing
of c01 and c23. Of the 1,062,623 overlapping combinations outside the perpendicular crossing, these rules flag 71.8%
(762,596). The rest are exactly the pairs that involve a turn connector:

| Pair | Overlapping combinations | Flagged by the straight rules |
|---|---:|---:|
| s0 x c03, s3 x c03, s1 x c21, s2 x c21 (section against a turn) | 19,769 to 19,790 each | 0% |
| c01 x c03, c01 x c21, c03 x c23, c23 x c21 (diverging and merging) | 41,575 to 41,576 each | 0% |
| c03 x c21 (the two turns) | 83 | 0% |
| c03 x c03, c21 x c21 (same turn) | 50,725 each | 46.3% (the same-seclet rule covers equal lanes only) |

Adding a station rule for the turn routes (as the straight routes have) flags 77.3% (820,972) and still nothing
between the diverging and merging connectors. The conflict regions of different lanes are not a lane apart: on the
curve the boxes of neighbouring lanes overlap although the lane centres are 4 m apart (five lane pairs overlap on c03 x
c03 against three on c01 x c01). Enumerating all seclet pairs finds 22 pairs with overlaps, 11 of them involving a
turn.

### 2. The template mirrored the lane of the turn connector length (fixed)

`arclength_from_sec_a_to_sec_b_on_lane_k` is the connector length that decides when a car leaves the connector. The
template passed the technical lane index to the native function `arclengthCubicBezierFromEndPoints` (search for it in
[EnvModel_Sections.tpl](../src/templates/EnvModel_Sections.tpl)), which offsets the lane the other way round and
rounds to whole metres. The simulation draws lane k at lateral coordinate `lat_max - 4k` (lane 0 has the largest
lateral coordinate). For the straight connectors every lane has the same length, so nothing is visible; for the turns:

```text
c03: simulation [67.6, 92.2, 116.8]  template constants before the fix [116.0, 92.0, 68.0]
c21: simulation [116.8, 92.2, 67.6]  template constants before the fix [68.0, 92.0, 116.0]
```

(`python -m morty.junction_conflict_geometry lengths`; the template constants are a Python re-implementation of the
native function, and equal the `arclength_from_sec_0_to_sec_3_on_lane_k` constants of a generated model.) A car on
lane 0 of c03 needed 116 units in the model for a curve that is drawn 67.6 units long. Rounding costs up to half a
metre per connector, here at most 0.2 m.

Fixed on 2026-12-22 in the template: it passes the mirrored index (`NUM_TECHNICAL_LANES - 1 - [lane]`), so the
constants are now 68, 92, 116 (c03) and 116, 92, 68 (c21) units. The cause is the direction of the y axis. The
native function and the road graph painter (`lane_correction_length` in [road_graph.cpp](../src/road_graph.cpp))
offset lane k along the ortho (y, -x) of the heading by (lanes - 1 - k - (lanes - 1) / 2) lane widths, which puts
lane 0 on the right with the y axis pointing up. In highway-env the y axis points down, and the simulation, the input
mapping and the trace extraction (`extractVehPosFromNusmvFile`) put lane k at `lat_max - 4k`: lane 0 is the right
lane there too. So the same coordinates make c03 a left turn with lane 0 outside for the painter, and a right turn with
lane 0 inside in the simulation. Only task 11 has fixed sections with a fixed connection, the branch of the template
that calls this function; the generated task-11 model differs in 16 constant definitions (lanes 0 and 2 of the curved
and of the unconnected section pairs) and in nothing else. The branch for random road graphs
(`arclengthCubicBezierFromStreetTopology`) keeps the painter's lane order; no task uses it with turns. The evaluator's
variant option `lanes=fixed` (the default) used to mirror the generated constants and now keeps them; `lanes=raw` now
mirrors them back to the order of rounds R1 and R3. `test_junction_model_connector_lengths_follow_the_simulations_lanes`
compares a generated model with the drawn curves.

### 3. The same-seclet spacing rule leaks on the tight turns

The model keeps two cars on one seclet more than one vehicle length (64 units) apart (touching boxes count as colliding).
That is exact on straight seclets, but on a curve the end edges of the two boxes fan out and the corners still overlap
beyond 64 units:

```text
model rule: cars on the same seclet and lane are kept more than 64 units apart
OK  c01 lane 0, 2, 4: boxes overlap up to a spacing of 63 units      (c23 the same)
OK  c03 lane 0: 62 units                 GAP c03 lane 2: 65 units     GAP c03 lane 4: 66 units
GAP c21 lane 0: 66 units                 GAP c21 lane 2: 65 units     OK  c21 lane 4: 62 units
```

The overlap there is shallow (at most 0.29 m) but real, and an earlier version of the zone generator produced
witnesses with two cars on one lane of c03 overlapping by 0.30 m, which is how it was found. The zone generator adds a
spacing band `abs(pos_i - pos_j) <= gap` for these lanes and nothing for the others (`python -m
morty.junction_conflict_geometry spacing`).

### 4. Other places that assumed straight routes

All but the add-on that forbids the turns now follow the route of each car; see
[Route-aware Live Loop](#route-aware-live-loop).

- Native observation mapping, [interactive_testing.cpp](../src/interactive_testing.cpp) (fixed): the connectors 0 to 3
  and 2 to 1 were skipped for task 11 by hard-coded ids. The position on a connector was `best_rel * total_len` of the
  centre line (lane 1), while the model counts the arclength of the car's own lane. A round trip in the Python geometry
  (place a car at position p on lane k of a turn, project it onto the centre line, read the arclength) gives errors of
  +22.8 units on the lane with the short curve (67.6 units) and -24.0 units on the lane with the long curve (116.8
  units), that is +5.7 m and -6.0 m, growing from zero at the start of the connector, and none on lane 1 or on the
  straight connectors (`python -m morty.junction_conflict_geometry mapping` models this former mapping).
- Python (fixed): `junction_route` and `recycle_junction_vehicles` in [morty_helper.py](morty_helper.py) treated a car
  as having crossed the junction when it was beyond the start of the straight exit section of its parity; a car that
  turned never satisfied that, so it would not have been recycled. The goal in
  [task_11.tpl.json](master_templates/task_11.tpl.json) (`SPEC`) was "every car on its straight exit".
- Model: `UCD_ADDONS` forbids the two turn connectors (still, until the zones are part of the generated models) and
  `NONEGO_ALLOWED_SECTIONS` lists only the straight routes. Every connector of task 11 has a speed limit of 20 m/s
  (the `UCD_EXP_NUM == 11` branch in [EnvModel_Behavior_Nonego.tpl](../src/templates/EnvModel_Behavior_Nonego.tpl),
  next to "An observed overspeed on a connector must decrease"); it applies to the turns. A lower limit for the turns
  is a parameter now, see [Controller and Turn Speed](#controller-and-turn-speed).
- Controller, [morty.py](morty.py): the acceleration and steering of every car were computed in the frame of its start
  section, which a turning car leaves by 90 degrees. Task-11 cars now use their own frame (same section).

## The Bounding-Box Encoding

### Zones

For every seclet pair that can collide and every lane pair, the overlapping (position, position) combinations are
covered by K axis-aligned boxes (open intervals, one per seclet). A car is "in a zone" if it is on the seclet and
lane and strictly inside the interval; two cars collide if each is in the matching interval of one box. A real
example from the generated text (K=1, cars 0 and 1 may turn, lines wrapped here; the number after `m1` is the
negative bound -1):

```text
DEFINE veh_2_zone_c01_l0_m1_78 := veh___629___.is_traversing_from_sec_0_to_sec_1 = 1 & veh___629___.lane_coordinate = 0
                                  & veh___629___.abs_pos > -1 & veh___629___.abs_pos < 78;
DEFINE veh_0_zone_c03_l0_m1_64 := veh___609___.is_traversing_from_sec_0_to_sec_3 = 1 & veh___609___.lane_coordinate = 0
                                  & veh___609___.abs_pos > -1 & veh___609___.abs_pos < 64;
DEFINE veh_2_and_veh_0_zone_c01_c03 := (veh_2_zone_c01_l0_m1_78 & veh_0_zone_c03_l0_m1_64)
                                       | (veh_2_zone_c01_l0_m1_95 & veh_0_zone_c03_l2_1_88) | ...;   -- 8 terms
INVAR cnt = 0 | !veh_2_and_veh_0_zone_c01_c03;
```

(`cnt = 0` exempts the observation, as for the other collision invariants.) The pairs are s0 x c03, s3 x c03, s2 x c21,
s1 x c21 and c01 x c03, c01 x c21, c03 x c23, c21 x c23, c03 x c21, c03 x c03, c21 x c21; c01 x c23 stays with the
factored crossing rule. Only pairs of cars whose location flags are variables in the generated model get zones, so a
statically specialised model only receives the zones of the routes it allows.

- **Exactness.** Every integer position is sampled (the model's positions are integers), and an open interval with a
  margin of one unit contains exactly the sampled positions, so the zones contain every integer position pair whose
  boxes overlap (a larger margin is conservative). `python -m morty.junction_conflict_geometry rules --rules
  same,route_straight --zones <pairs> --k 1` reports that 1,062,623 of 1,062,623 overlapping combinations (outside
  the c01 x c23 crossing) are flagged, for K=1 and for K=4, and 100% for every pair. The rounds with zones before R11
  (R4, R5, R6, R8, R9, R10) came from a scratch generator that sampled every second unit, used a margin of four units
  for K=1 (conservative but looser) and had no spacing band; R9 also tried margin 0, which is not sound on that grid.
- **Tightness.** A single box per lane pair over-approximates the overlap region (cells inside the boxes divided by
  true overlapping cells), for exactly the seclet pairs the evaluator uses:

  | K per lane pair | 1 | 2 | 3 | 4 |
  |---|---:|---:|---:|---:|
  | Boxes in total | 85 | 170 | 250 | 330 |
  | Over-approximation | x1.39 | x1.25 | x1.19 | x1.16 |

  Per seclet pair (cell-weighted, K=1 / K=4): section x turn connector 1.8 / 1.2; connector x connector 1.15 to 1.27 /
  1.09 to 1.20; the two turns c03 x c21 81 / 31 (83 overlapping cells along thin diagonals, so a rectangle fits
  badly).
- **Vehicle sizes.** The model is generated per vehicle-size configuration (sixteen, tried in priority order). Zones
  generated for the largest box (9x9) cover the overlaps of all fifteen smaller configurations (`python -m
  morty.junction_conflict_geometry sizes --k 1 --only <the evaluator's pairs>`: not covered 0 in all 16), with 1.4x
  (9x9) to 9.9x (6x6) as many zone cells as that vehicle's overlapping position pairs. Zones generated per configuration
  are exact for each by construction; solves with the smaller vehicles were not run.
- **Size.** On the observation of s110 c0: shipped model 2,985 statements, 661 KB. Cars 0 and 1 may turn, K=1: 3,337
  statements, 726 KB (25 pair predicates, 241 terms); K=4: 4,153, 897 KB. All approaching cars turn, K=1: 3,561
  statements, 772 KB (76 pairs, 12 spacing bands); K=4: 4,605, 1,037 KB. The number of location flag variables stays
  24 in the static models (40 in the all-cars choice model). Generating the model takes about 1.3 s (native
  expansion) and the zone text about 2 s (cold caches).

### Static route specialization

For every query the routes of the cars are fixed from outside: a car on its approach section gets either its straight
exit or its turn exit as the only allowed exit (`NONEGO_ALLOWED_SECTIONS` of that car is its source and that exit),
cars past the divergence keep the exit they head to, and the goal is every car on its assigned exit section with
`abs_pos > 5`. The model is then generated per distinct assignment, which keeps the flag count at 24. The assignments
used here pick the turners by car id (`turners=0+1`, `0+1+4+5`, `all`), which is arbitrary; the policy that decides who
turns in a real run does not exist yet. A model that changes with the assignment needs a new nuXmv session (0.2 to
0.5 s to start, measured for several models) whenever the assignment changes, so the persistent session of the shipped
model, which is reused across cycles, would be reused less.

The alternative modes remain in the evaluator for comparison: `choice` (the cars of `turners` may take either exit and
the solver chooses) and `frozen` (as `choice`, plus a frozen per-car route variable that the observation pins to the
assignment). Both were more expensive (see the round catalogue).

### Witness check

Every witness of every variant is replayed against the real geometry (`junction_conflict_geometry.witness_overlaps`):
at every state after the observation (state 0 is exempt, as in the model) the vehicle boxes of all pairs are tested. An
overlap deeper than 0.1 m fails the evaluation of a zone variant. The shipped straight model itself leaves up to
0.04 m at the crossing of c01 and c23 (rounding of the crossing-zone constants), which is why shallower overlaps are
counted separately (`shallow_overlaps`) and not as a failure.
With `--substeps` the boxes are also tested at a quarter, half and three quarters of every step on the linearly
interpolated route position (informational; see [Between-Step Overlaps](#between-step-overlaps)).

Negative control: in a smoke run of two queries the same turn assignment without zones produced 7 overlaps deeper than
0.1 m (the deepest 3.58 m, a full box width), the zone variants none.

## Measurements

All times are seconds of one query on a fresh nuXmv session (including its 0.2 to 0.5 s start-up), bound 40, two solver
processes at a time unless stated. Absolute values depend on the load; compare variants within a round only. "Base" is
the shipped compact model with every car going straight, on the same observation. "d" is the depth of the first
witness, "turn" the number of cars that use a turn connector in the witness.

### Final matrix (round R11)

Variant names read `a<N>k<K>`: `a3` cars 0 and 1 may turn, `a2` cars 0, 1, 4, 5, `a1` all approaching cars; `k1`/`k4`
zones with K boxes per lane pair. All use exact zones, spacing bands and the connector lengths in the simulation's lane
order (the evaluator mirrored the template's constants then; the template has them in that order since finding 2 was
fixed).

| Query | base | a3k1 | a3k4 | a2k4 | a1k1 | a1k4 |
|---|---|---|---|---|---|---|
| s110_c0 | 14.5 s (d11) | 38.3 s (d12, 2 turn) | 38.9 s (d12, 2 turn) | 41.2 s (d11, 4 turn) | 30.9 s (d10, 8 turn) | 34.5 s (d10, 8 turn) |
| s110_c1 | 11.0 s (d10) | 5.2 s, no plan | 6.4 s, no plan | 7.8 s, no plan | 18.7 s (d9, 8 turn) | 36.1 s (d9, 8 turn) |
| s110_c2 | 9.8 s (d10) | 40.1 s (d16, 1 turn) | 48.6 s (d16, 1 turn) | 51.6 s (d13, 3 turn) | 6.2 s, no plan | 8.1 s, no plan |
| s111_c0 | 18.2 s (d12) | 18.1 s (d11, 2 turn) | 25.1 s (d11, 2 turn) | 40.7 s (d11, 4 turn) | 17.1 s (d9, 8 turn) | 23.8 s (d9, 8 turn) |
| s111_c1 | 15.8 s (d11) | 21.6 s (d11, 2 turn) | 33.3 s (d11, 2 turn) | 41.9 s (d11, 4 turn) | 17.9 s (d9, 8 turn) | 24.5 s (d9, 8 turn) |
| s111_c2 | 9.1 s (d10) | 23.1 s (d11, 1 turn) | 20.2 s (d11, 1 turn) | 47.6 s (d13, 2 turn) | 33.4 s (d11, 6 turn) | 23.3 s (d9, 6 turn) |
| s111_c3 | 6.0 s (d9) | same as base | same as base | 19.6 s (d12, 1 turn) | 21.9 s (d11, 5 turn) | 27.4 s (d10, 5 turn) |
| s111_c4 | 9.5 s (d9) | same as base | same as base | 27.6 s (d12, 1 turn) | 8.7 s, no plan | 22.7 s (d9, 5 turn) |
| s111_c5 | 2.4 s (d7) | same as base | same as base | same as base | 10.1 s (d10, 3 turn) | 11.2 s (d10, 3 turn) |
| s111_c6 | 3.7 s (d8) | 5.5 s (d8, 1 turn) | 7.8 s (d8, 1 turn) | 7.7 s (d8, 1 turn) | 5.7 s, no plan | 7.2 s, no plan |
| s111_c7 | 4.4 s (d8) | 3.4 s (d7, 1 turn) | 3.7 s (d7, 1 turn) | 3.6 s (d7, 1 turn) | 4.4 s, no plan | 5.6 s (d7, 3 turn) |
| s111_c8 | 2.6 s (d7) | 2.8 s (d6, 1 turn) | 3.3 s (d6, 1 turn) | 3.2 s (d6, 1 turn) | 2.6 s (d6, 2 turn) | 2.4 s (d5, 2 turn) |

"Same as base": no approaching car is among the turners, so the assignment is the straight one. Summary over the
queries that have a turner (time over all of them / over the plans only, ratio to base on the same queries):

| Variant | Queries | Plans | No plan | Time vs base | Plans only | Turning cars | Overlaps > 0.1 m |
|---|---:|---:|---:|---:|---:|---:|---:|
| a3k1 | 9 | 8 | 1 | 158 s vs 89 s = 1.77x | 1.96x | 11 | 0 |
| a3k4 | 9 | 8 | 1 | 187 s vs 89 s = 2.10x | 2.32x | 11 | 0 |
| a2k4 | 11 | 10 | 1 | 292 s vs 105 s = 2.80x | 3.04x | 22 | 0 |
| a1k1 | 12 | 8 | 4 | 178 s vs 107 s = 1.66x | 1.92x | 48 | 0 |
| a1k4 | 12 | 10 | 2 | 227 s vs 107 s = 2.12x | 2.26x | 56 | 0 |

The per-plan time ratio over all five variants (44 plans) ranges from 0.77x (s111_c7, a3k1) to 5.27x (s110_c2, a2k4),
median 2.22x. The first witness depth differs from the shipped one in both directions (shorter in 3 to 7 plans per
variant, longer in 2 to 4): the goal is a different one (turn exits), so depths are not compared one to one. Plan,
no-plan, depth and number of turning cars are the same in all 45 (query, variant) pairs, base included, of the
repetition (round R12). Its total times are 1.84x, 1.88x and 2.17x of base for a3k1, a1k1 and a1k4 against 1.77x,
1.66x and 2.12x in R11: totals repeat within 10%, single queries between 0.8x and 1.7x of the first run.

### The same models without zones, and the cost of the capability

The coarse zones of round R8 (2-unit grid, margin 4 units, no spacing band; K=1) against the same model without zones,
on the same twelve queries (the number of queries is the number that has a turner for the policy). The overlap
threshold of that round was 0.3 m, so the spacing leak of finding 3 (at most 0.29 m) is below it:

| Policy | Without zones | With zones | Witnesses with an overlap (0.3 m) without / with zones |
|---|---|---|---|
| A1: all approaching cars turn | 1.25x, 12 plans | 1.94x, 8 plans, 4 no plan | 12 of 12 / 0 of 8 |
| A2: cars 0, 1, 4, 5 | 1.78x, 11 plans | 2.76x, 10 plans, 1 no plan | 10 of 11 / 0 of 10 |
| A3: cars 0, 1 | 1.46x, 9 plans | 1.26x, 7 plans, 2 no plan | 8 of 9 / 0 of 7 |

Zones add about 1.8x on top of the unsound models for A1 and A2 and nothing visible for A3 (on the queries in which the
zone variant found a plan). The models in which the cars *may* turn but the solver chooses (rounds R1, R3, R5, R10) are
more expensive than the specialised ones, even when nobody turns in the plan:

| Capability (goal: all straight unless stated) | Time vs base |
|---|---:|
| cars 0 and 1 may turn (R3 `c1route`, template rules only, raw lanes) | 1.68x |
| cars 0 to 3 may turn (R3 `c2route`, template rules only, raw lanes) | 2.76x |
| all cars may turn (R1 `turnroute`, template rules only, raw lanes) | 3.72x |
| all cars, zones K=1, goal: four of them turn (R5 `z1`, six queries, 150 s limit, mirrored lanes) | 7.27x, one timeout |

In round R7 the model with a frozen route variable per car and all cars straight costs 4.63x; setting the same-seclet
relation of all cross-parity pairs to FALSE (valid only if nobody turns) brings that to 2.78x, so the cross-parity
same-seclet logic that the compact model had folded away is a large part of the price of capability, consistent with the
ordering above. Specialising the model per query avoids paying for pairs that cannot share a seclet under the chosen
routes.

### No-plan answers

A no-plan answer under static specialization means: with these routes, these zones and the bound of 40, no plan was
found. Two things influence it, both visible in the data:

- **Tightness of the zones.** With all approaching cars turning, the queries without a plan shrink as K grows: 4 of 12
  with K=1 and 2 of 12 with K=4 (round R11); on the five queries that had no plan in R11 for some variant, K=8 leaves 2
  and K=24 leaves 1 for all-turn (round R13). Only s111_c6 has no plan even with K=24. s110_c2 needs K=24 (no plan with
  K=1, 4 or 8); s111_c4 and s111_c7 are found from K=4.
- **The route assignment.** The same query can have a plan for another assignment: s110_c1 has none when cars 0 and 1
  turn (K=1, 4, 8 and 24 alike) or when cars 0, 1, 4 and 5 turn (K=4), but has plans when all approaching cars turn (8
  turning cars, d9). s110_c2 is the opposite: it has plans when cars 0 and 1 turn (K=1, 4, 8, 24) and when cars 0, 1, 4
  and 5 turn (K=4), but needs K=24 when all of them do.
- **Not the diagonal of the two turns.** Finer boxes only for the pair of the two turns (c03 x c21, 16 or 24 boxes)
  changed no outcome compared with the same K without them (round R14: five queries, three variants), so that region
  is not what costs the plans.

The no-plan outcomes are also cheap (4.4 to 8.7 s in R11). A policy that tries the next assignment on "no plan" would
pay that price once per rejected assignment.

### Between-step overlaps

The model checks collisions at the step boundaries only (see [CROSSING_ENCODING_EVALUATION.md](CROSSING_ENCODING_EVALUATION.md)).
With `--substeps` the boxes are also tested at a quarter, half and three quarters of every step. In the final matrix
all 12 witnesses of the shipped model contain such overlaps (118 events deeper than 0.1 m, 9.8 per witness); the turn
variants have 3.9 to 7.6 per witness (a3k1 7.6, a3k4 5.9, a2k4 6.7, a1k1 3.9, a1k4 4.0). Example (s111 c1, shipped
model, cars 0 and 5 crossing on c01 and c23): car 0 goes from position 55 to 90 and car 5 from 28 to 50 within one
step; at the two states the boxes are 2.2 m and 1.7 m apart, halfway through they penetrate by 0.54 m and at 60% of the
step by 1.09 m. This is the existing limitation of the discretised model, not something the zones introduce: it
shows in every witness of the shipped model. It means that "collision-free witness" here means collision-free at the
model's sampling instants.

## Controller and Turn Speed

Measured on 2026-12-21 on Linux (Intel Core i7-13850HX, 14 cores, bundled nuXmv 2.1.0 `external/linux64`). The final
matrix repeated there (round R16, six workers) reproduced R11: the same plan or no plan, depth and number of turning
cars in all 66 pairs of query and variant, no overlap deeper than 0.1 m, 1.70x to 2.87x of base (plans only 2.00x to
3.08x, median per plan 2.06x).

### The controller followed the start section

[morty.py](morty.py) turns the first plan points into one action per car: the acceleration that reaches the next point
and a pure-pursuit steering angle towards the second-next one. It measured both in the frame of the section the car
started on (`egos_frames`), so after a turn of 90 degrees the car saw no progress along that axis (and braked) and
steered against an offset that was really its distance ahead. [evaluate_turn_control.py](evaluate_turn_control.py) runs
the controller with highway-env's kinematic vehicle on plans: `step` puts the car onto every plan point first (as a
full replan from the observed state does), `follow` starts it 1 m and 3 degrees off and never resets it (as following
a stored plan does). On the 144 car plans of the a3k1 and a1k4 witnesses of R16 (turns at up to 20 m/s), position error
after a step:

| Controller | Turn, step p90 / max | Turn, follow p90 / max | Straight, follow p90 / max |
|---|---|---|---|
| Frame of the start section (before) | 2.31 / 3.70 m | 8.27 / 38.76 m | 1.41 / 2.76 m |
| Own frame of the car (now) | 1.95 / 3.09 m | 2.18 / 3.63 m | 1.42 / 3.19 m |

Task-11 cars now measure in their own frame (`own_control_state` in [morty_helper.py](morty_helper.py)); other tasks
keep the section frame. On a straight road both frames give the same steering angle (the angle to the target minus the
heading does not depend on the frame) and the same acceleration up to the cosine of the heading error, so the straight
routes are driven as before. The bench and morty.py share `control_state`, and the bench's constants are checked
against morty.py by a test.

### Turn speed

The model allows 20 m/s on every connector, and the witnesses use it: on the turn connectors the cars of the R16
witnesses drive at 13 m/s in the median, 19 m/s at p90 and 20 m/s at most, on lane radii of 11 to 19 m. The steering
command is held for a whole policy step (0.5 s), so the tracking error grows with the speed in the car's own frame
too. Constant-speed drives along the real curves (`--synthetic`, both turns, lanes 0, 2 and 4), largest lateral error
(across the planned heading); the straight connector at the same speed has none in `step` mode and 0.3 to 0.6 m in
`follow` mode (the start offset):

| Speed (m/s) | 4 | 5 | 6 | 7 | 8 | 10 | 12 |
|---|---:|---:|---:|---:|---:|---:|---:|
| `step` | 0.54 m | 0.63 m | 0.71 m | 0.79 m | 0.81 m | 0.97 m | 1.17 m |
| `follow` | 0.85 m | 1.03 m | 1.18 m | 1.32 m | 1.35 m | 1.67 m | 1.98 m |

The box of the 9x9 model (16 x 3.58 m) leaves 0.79 m beside the simulated car (5 x 2 m) and 5.5 m before and behind it;
the sixteen configurations leave 0.16 to 0.79 m beside it and 0 to 5.5 m before and behind. The frame of the start
section ends up to 17 m (15 m/s) and 29 m (20 m/s) off the plan in `follow` mode.

The template parameter `UCD_JUNCTION_TURN_MAX_SPEED` (m/s, task 11 only, default 20) is the speed limit on connectors
between sections of different angles, including the rule that lets an observed overspeed decay
([EnvModel_Behavior_Nonego.tpl](../src/templates/EnvModel_Behavior_Nonego.tpl), search for `connector_max_speed`).
With the default, the generated models have the same statements as before (checked for the shipped model and a turning
one). The task-11 overlay sets 8 m/s (see the end of the next section); while its add-on forbids the turns, the
generated models are the same as with the default (checked for the 9x9 configuration).

### Cost with a turn speed (round R17)

The final matrix with the turn speed at 6 m/s (the highest at which the `step` error above stays within 0.79 m) and at
8 m/s. With the evaluator option `turn_speed` a car is only assigned its turn if it can still slow down to that speed
before the connector (the model brakes by at most 3 units per step and step); otherwise it goes straight. At 6 m/s, 18
of the 67 approaching cars of the fixture could not (they were observed in straight runs, close to the junction at up
to 15 m/s), at 8 m/s 8 could not. Ratios are to base over the queries with a plan, with plans / no plan in brackets;
"+n" is the mean extra depth of the first witness. Twelve workers ran at the same time; R16 ran with six.

| Variant | R16 (20 m/s) | 8 m/s | 6 m/s |
|---|---|---|---|
| a3k1 | 2.00x (8 / 1) | 3.25x, +2.7 (7 / 2) | 4.24x, +3.5 (6 / 0) |
| a3k4 | 2.53x (8 / 1) | 3.06x, +2.4 (7 / 2) | 4.00x, +3.2 (6 / 0) |
| a2k4 | 3.08x (10 / 1) | 3.61x, +2.8 (9 / 2) | 6.13x, +4.5 (11 / 0) |
| a1k1 | 2.07x (8 / 4) | 6.69x, +4.7 (7 / 5) | 12.19x, +7.0 (9 / 1, 2 timeouts of 300 s) |
| a1k4 | 2.15x (10 / 2) | 4.73x, +3.4 (8 / 4) | 10.56x, +6.5 (12 / 0) |
| Per plan: median, max | 2.06x, 5.99x | 2.93x, 12.67x | 5.14x, 20.69x |

At 6 m/s the variants with cars 0 and 1 run on 6 instead of 9 queries: in three more of them both cars are too late to
turn. A slow turn
makes the plans deeper, and the cost of a query grows steeply with its first satisfiable depth (see the
[profile](JUNCTION_MC_PROFILE_AND_ABLATIONS.md#cost-profile)), so the turn speed costs more than the zones. Every witness
keeps the limit on the turn connectors (at most 6.0 and 8.0 m/s) and none has an overlap deeper than 0.1 m.

Tracking on these witnesses in the car's own frame (the straight steps include the model's lane changes, which move a
car 2 m sideways within one step):

| Witnesses | Turn, step p90 / max | Straight, step p90 / max | Turn, follow p90 / max | Straight, follow p90 / max |
|---|---|---|---|---|
| 6 m/s (352 car plans) | 1.25 / 2.31 m | 2.00 / 2.38 m | 1.35 / 4.30 m | 1.53 / 4.06 m |
| 8 m/s (304 car plans) | 1.18 / 2.47 m | 2.00 / 2.48 m | 1.49 / 5.22 m | 1.49 / 5.64 m |

The frame of the start section reaches 51 m and 34 m in `follow` mode on the same plans. With either limit the turns
are tracked as well as the straight driving. The task-11 overlay therefore uses 8 m/s: on these plans the two limits
are tracked alike, while 6 m/s doubles the model-checking cost and timed out twice. With the steering held for a
policy step, 6 m/s kept the error of the constant-speed drives within the lateral reserve of the widest box (0.71 m
against 0.79 m, 8 m/s: 0.81 m); with steering at every frame both stay below 0.05 m (next section). The observations come from runs
without turns, so the fixture overstates how many cars are late; a policy that assigns the routes when the cars spawn
would avoid late turners, but not the deeper plans.

### Steering at every frame

The pure-pursuit steering was held for a whole policy step (0.5 s, 30 simulation frames) and aimed at the second-next
plan point, one second ahead, so a car cut the corners of the turns. With `UCD_STEER_EVERY_FRAME` (true for task 11,
false in the central config) the steering is recomputed at every frame with the same law in the car's own frame,
aimed at the next plan point, the one the car is to reach at the end of the step. Once that point is less than
0.25 m ahead (the car has nearly reached or passed it), it aims 0.25 m ahead on the polyline through the following
plan points, so it never steers at a point behind the car (`FrameSteering` in [morty_helper.py](morty_helper.py),
`FRAME_STEERING_MIN_AHEAD` in [morty.py](morty.py)). The acceleration is unchanged. The two parts need each other:
steering every frame at the second-next point gained 10 to 30%, and steering at the next point once per step was
unstable (up to 16 m off in `follow` mode). Together the car drives the arc through the next point, which matches a
curve. Of the guard distances 0, 0.25, 0.5 and 1 m, 0 m let the car swerve when it passed the point (up to 7.5 m),
1 m cost precision at the end of every step (p90 0.36 instead of 0.24 m at 6 m/s), and 0.25 m keeps the precision of
0 m with fewer swerves.

Largest lateral error on the turns of constant-speed drives (both turns, lanes 0, 2 and 4), `step` / `follow`:

| Steering | 6 m/s | 8 m/s | 10 m/s | 12 m/s | 15 m/s | 20 m/s |
|---|---|---|---|---|---|---|
| Held for the step | 0.71 / 1.18 m | 0.81 / 1.35 m | 0.97 / 1.67 m | 1.17 / 1.98 m | 1.25 / 2.18 m | 1.88 / 3.33 m |
| Every frame | 0.03 / 0.08 m | 0.03 / 0.13 m | 0.06 / 0.17 m | 0.10 / 0.29 m | 0.18 / 0.45 m | 0.16 / 0.49 m |

Lateral error p90 / max on the R17 witnesses, both in the car's own frame:

| Witnesses, steering | Turn, step | Straight, step | Turn, follow | Straight, follow |
|---|---|---|---|---|
| 6 m/s, held | 1.05 / 2.27 m | 2.00 / 2.38 m | 1.15 / 3.96 m | 1.43 / 4.05 m |
| 6 m/s, every frame | 0.24 / 1.66 m | 0.18 / 1.84 m | 0.35 / 1.82 m | 0.35 / 5.08 m |
| 8 m/s, held | 1.01 / 2.46 m | 2.00 / 2.48 m | 1.32 / 3.41 m | 1.38 / 3.36 m |
| 8 m/s, every frame | 0.16 / 1.47 m | 0.15 / 1.84 m | 0.36 / 2.31 m | 0.31 / 1.74 m |

The remaining maxima come from the plans: the model changes lanes by 2 m within one step, also at walking speed. The
5.08 m are a car on section 1 that its plan moves 6 m sideways (three lane changes in a row) while it drives 2.3 m at
0.5 to 2 m/s; steering at every frame follows such a plan more eagerly than the held steering and, without replanning
(`follow`), overshoots further. Along the plan, the acceleration law saturates as before, so the position error p90 in
`follow` mode only drops from 1.35 to 1.32 m (6 m/s) and from 1.49 to 1.38 m (8 m/s) on the turns. With steering at
every frame, the controller no longer forces a low turn speed; 8 m/s already mean 5.8 m/s² of lateral acceleration on
the inner lane of a turn.

Steering at every frame needs `UCD_HEADING_ADAPTATION: 0`, which task 11 sets (the central config keeps -0.5 and no
longer makes it final). The input mapping adds the heading adaptation times the lateral velocity to the observed
lateral position (`convertHEToMC` in [interactive_testing.cpp](../src/interactive_testing.cpp)); at -0.5 it moves a
car half a second further sideways. That compensates for the lag of the held steering, but a car that reaches its plan
point arrives still angled towards it, and the extrapolation pushes it into the next lane. Share of the steps of the
R17 witnesses (`step` mode, both turn speeds) after which the mapped lane differs from the planned one (mapped lateral
offset over 1 m):

| Steering | Heading adaptation -0.5 | -0.25 | 0 |
|---|---:|---:|---:|
| Held for the step | 37.1% | 27.4% | 23.0% |
| Every frame | 31.5% | 5.0% | 1.4% |

With -0.5, the first live run with steering at every frame (seed 111) ran blind after a few cycles: two cars that the
plan moved half a lane towards each other were both mapped into the middle lane, 0.5 m apart.

Closed loop: four seeds of task 11 (`--live`, eight runs of 10 minutes, all at the same time), held steering with
-0.5 against steering at every frame with 0. Policy steps reached and the first incident:

| Seed | Held, -0.5 | Every frame, 0 |
|---:|---|---|
| 111 | 65, none | 40, crash (cars 1 and 7) |
| 112 | 48, none | 42, none |
| 113 | 50, none | 50, none |
| 114 | 48, crash (cars 2 and 7 at the crossing) | 56, none |

One crash each, in different seeds and of different kinds, so the four seeds do not tell the two apart. The crash at
seed 111 shows a risk of the faithful steering: near the end of section 2 the plans let cars change lanes in every step
at walking speed (task 11 inherits `MIN_TIME_BETWEEN_LANECHANGES` 0 and `UCD_MIN_VELOCITY_TO_ALLOW_LC` 1 m/s from the
central config; tasks 0 to 4 use 0.5 s and 10 m/s). The car at 2.6 m/s followed a 2 m jump with a heading 33 degrees
off the road and touched the car beside it, while the model places both boxes along the lane. The held steering
smoothed such zig-zags out. Restricting the lane changes of task 11 would address the plans themselves; it was not
tried.

## Route-aware Live Loop

Date: 2026-12-22, Linux. The places of findings 2 and 4 that assumed the straight routes now follow a route that
`NONEGO_ALLOWED_SECTIONS` fixes per car (it is used with `COMPACT_LOCATION_STATE`, which task 11 sets). A car listed
with its source section and one exit has that route (sections 0 and 1: straight on; 0 and 3: right turn), a car listed
with both exits may take either, and a car without an entry may use every section. The task-11 overlay still lists the
straight routes and forbids the turn connectors, so apart from the turn lengths the live models are the ones before.

- **Connector lengths per lane**: the template no longer mirrors the lane (finding 2).
- **Input mapping** (`prepareInputForMortyUCD` in [interactive_testing.cpp](../src/interactive_testing.cpp)): instead
  of skipping the two turn connectors by id, the mapping considers only the sections and connectors of each car's
  allowed sections, so it never places a car on a seclet for which the model has no state. On a curved connector the
  position is the arclength along the car's own lane, as the model counts it and as the trace extraction and
  `future_point_world_coords` place a car: the car is projected onto that lane's curve. The lane itself still comes
  from the centre line, whose lateral offset is within 0.17 m of the lane's on the turns, so that no lane decision
  changes. Straight connectors and sections are mapped as before. Check through the native library: cars placed at 5%
  to 95% of every lane of the four connectors (60 placements, two cars each) were mapped onto the connector and lane
  they were on and within 0.6 units of the exact position if the connector is on their route (the centre line was off
  by up to 24 units on the turns), and onto their own route otherwise. The native test
  `Task11MapsTheCarsOwnRouteAndMeasuresTurnsAlongTheirLane` places a turning car 95% along the outer lane of the
  right turn and a straight car at the same pose; the former mapping fails it, and not only by the position: it puts
  the straight car onto the other road's connector 2 to 3, where the model has no state for it.
- **Recycling and goal**: `junction_exits` in [morty_helper.py](morty_helper.py) takes the exits of each car from the
  allowed sections, and a car has crossed the junction once it is beyond the start of one of them (`furthest_exit`),
  so a car that turned is recycled (it never was). The goal of the overlay is "every car on section 1 or 3" instead of
  "even cars on 1, odd cars on 3"; the location flag of a section outside a car's allowed ones is the constant 0, so
  this is each car's own exit. On the twelve fixture queries the shipped model gives the same plans (same depths)
  with both goals, in 66.5 s against 67.1 s.
- **Native tests on Linux**: 75 of the 76 tests of [our_sample_test.cpp](../gtest/our_sample_test.cpp) pass, the first
  run on Linux, built with `TESTING_ENABLED` in a separate build directory. `nuXmvTests.basicRun` needs a
  `tmp/envmodel_config.tpl.json` and the build directory as working directory and aborts the run without them.

Live run with the straight routes (seed 111, `--live`, the setup of the four-seed comparison above, run alone): the
same crash in the same cycle as before these changes (cycle 40, cars 1 and 7 near the end of section 2), with no
blind step and 12 recycling events before it; `main.smv` carries the new goal. For the straight routes the changes
are invisible, as intended.

The same seed with a fixed right turn for car 0 (sections 0 and 3), a fixed left turn for car 1 (2 and 1) and the
turn ban removed, without zones: the input mapping put both cars onto their turn connectors as they entered (cycles 3
and 4), along their lanes and without a blind step, and their speeds came down towards the 8 m/s of the turns. In
cycle 7 car 1, at the end of its left turn, crashed into car 2, which drove straight on into section 1. The plan of
that cycle already overlaps the two by a full box width (c21 against c01, a pair the straight rules miss, finding 1),
and car 0 on its turn with car 6 on section 0 by 2.57 m (15 overlapping pairs in the plan,
`junction_conflict_geometry witness`): the missing zones, not the live loop. That run ended before a turned car
reached its exit, so the recycling of turned cars is checked only by the unit test.

Before a car can turn live, the zones have to become part of the generated models (item 3 of
[What Production Use Would Need](#what-production-use-would-need)); then the add-on that forbids the turns can go for
the cars that have them. The routes are fixed for a run: choosing them per query (item 1) needs a model per
assignment.

## Limitations and Open Items

- Twelve observations, one configuration (9x9), eight cars, one repetition per query; two solver processes ran
  concurrently in most rounds, so absolute times are inflated and a repetition differs by 10 to 15%. The solver
  start-up is included in every time.
- The zones and the witness check share one geometry implementation (`Junction.pose_along`, `box_depth`). They are
  independent of the model checker and of the encoding, but a common error (for example in the lane offsets or the
  heading) would pass both. The curve placement reuses the simulation's own functions. A reading of the native
  extraction (`extractVehPosFromNusmvFile` in [script.h](../include/vfmacro/script.h)) found the same lane offsets,
  control points and arclength placement (`pointAtRatio` turns the ratio into an arclength); the two were not compared
  numerically.
- No closed-loop run and no check of the animation. The turns were driven only by the controller bench (highway-env's
  kinematic vehicle on one plan at a time, no other cars).
- The ego vehicle is not part of the zones or the witness check. Cars that changed lane inside a step are interpolated
  linearly in the sub-step check only.
- Vehicle sizes: the matrices used only the 9x9 model. Round R15 solved the five queries without a plan for some
  variant with the next three configurations of the priority list. The zones of the largest vehicle cover the smaller
  ones (checked exhaustively).
- The cars that turn are picked by car id in the evaluation. There is no policy. The task-11 goal (every car on an
  exit) is the evaluator's goal for turning cars (every car on its assigned exit) whenever the allowed sections fix
  the routes.
- The turn speed of the overlay (8 m/s) was measured only offline (R17, together with 6 m/s). No clearance
  margin around the boxes beyond the model's own spacing rule.
- The earlier rounds R1 to R10 were produced by an untracked scratch harness; their definitions are recorded in the
  [round catalogue](#round-catalogue) and the raw data in `turning_rounds.json`. The rounds with zones among them (R4,
  R5, R6, R8, R9, R10) used the older coarse zones (2-unit grid, margin 4 units for K=1, no spacing band), which the
  tracked generator replaced. Rounds R11 to R17 and the smoke run were produced by the tracked evaluator and reproduce
  with the commands below. A rerun of the variants of R1 and R3 that the evaluator can express (`mode=choice`,
  `lanes=raw`, no zones) on three queries gave the same plan or no plan, depth and number of turning cars in all 9
  pairs.
- The native tests ran on Linux for the first time on 2026-12-22 (75 of 76 pass; see
  [Route-aware Live Loop](#route-aware-live-loop)). The turn speed parameter and the connector lengths are checked
  through the native library by Python tests (`test_junction_turn_speed_limits_only_the_turn_connectors`,
  `test_junction_model_connector_lengths_follow_the_simulations_lanes`), not by native tests.

## What Production Use Would Need

In the order in which the dependencies run. Done so far: the controller of task-11 cars measures in their own frame
and steers at every simulation frame (`UCD_STEER_EVERY_FRAME`, with `UCD_HEADING_ADAPTATION: 0`), the task-11
overlay limits the turns to 8 m/s (`UCD_JUNCTION_TURN_MAX_SPEED`), and items 2, 4 and 5 below
([Route-aware Live Loop](#route-aware-live-loop)), for routes fixed per car by `NONEGO_ALLOWED_SECTIONS`.

1. Decide which cars turn: a policy that supplies the routes per query (and retries another assignment on "no plan"),
   and the goal for the turning cars (`SPEC` of the overlay). A car must get its turn early enough to slow down to the
   turn speed: in the fixture 8 of 67 approaching cars could not at 8 m/s (18 at 6 m/s). For now a route is fixed per
   car for the whole run, and the goal accepts either exit.
2. Done: fix the connector length of the turns in the template (lane index mirror, finding 2). Only task 11 has fixed
   connectors; the rounding to whole metres stays (at most 0.2 m here).
3. Generate the zone text during model generation, per vehicle-size configuration and per route assignment (the
   evaluator appends it to the generated `EnvModel.smv`; model expansion plus zones is about 3 s per assignment and
   could be cached), together with the spacing bands, and remove the turn ban from `UCD_ADDONS` for the cars that may
   turn.
4. Done: make the native observation mapping route-aware: no hard-coded skip of the turn connectors, and the position
   on a connector from the arclength of the car's own lane (the centre-line mapping was off by up to 6 m on the outer
   lanes).
5. Done: make the Python recycling, the crossing detection and the goal route-aware (`junction_exits`).
6. Then a closed-loop evaluation with blind and crashed step counts and the minimum clearance in the simulation, and
   a decision on the between-step overlaps.

The measured cost to expect is 3.1x to 6.7x (turns at 8 m/s) or 4.0x to 12.2x (6 m/s) of the model-checking time of a
straight query (1.7x to 2.8x only with turns at 20 m/s, which the live loop cannot follow), plus a new solver session
whenever the route assignment changes.

## Round Catalogue

Every round used the twelve fixture queries unless stated. "x" is the time ratio to the base model of the same round
over the queries the variant solved; plans/no plan/timeouts are counts of queries. The data (per query) are in
[turning_rounds.json](benchmarks/task_11_junction/turning_rounds.json), keyed `R1` to `R17` with the variant
definitions next to them.

| Round | Question | Result |
|---|---|---|
| R1 | Cost of letting every car turn with the template's own rules (no zones, raw lanes) | goal all straight 3.72x; goal either exit 2.41x, 56 turning cars, witnesses shorter in 12 of 12 |
| R2 | Same-seclet pairs written as flag disjunctions instead of the integer comparison | shipped model 1.06x, turn model 3.92x: no gain |
| R3 | Partial capability (no zones, raw lanes) | cars 0, 1: 1.68x (goal straight), 1.69x (either exit); cars 0 to 3: 2.76x, 2.75x; cars 0 and 1 forced to turn: 4 plans, 8 no plan (car 0 or car 1 is already on its straight connector or exit in those eight observations) |
| R4 | First zone run, one query only (K=1, K=2, 2-unit grid) | 3.99x without zones, 4.31x K=1, 3.69x K=2 |
| R5 | Zones on the all-cars choice model, six queries, 150 s limit | no zones 3.75x; K=1 7.27x with one timeout; goal all straight 4.07x; one lane-independent box per seclet pair: 6 timeouts; goal every car turns 4.88x with one timeout |
| R6 | Frozen per-car route variable pinned by the observation, six queries | no zones 4.67x; zones 4.60x; two cars pinned to turn 3.70x (1 no plan); four 5.33x; all 2.51x (1 no plan); four without zones 4.12x |
| R7 | Ablation of the cross-parity same-seclet pairs (frozen model, all straight, four queries) | 4.63x; folded to FALSE 2.78x; guarded by the route variable 4.79x |
| R8 | Static route specialization, policies A1 to A3, with and without coarse zones | see the table above |
| R9 | The 7 cases of R8 without a plan, finer zones (K=4 and K=8, margin 0, 2-unit grid) | K=1: no plan in 7; K=4: plan in 6; K=8: plan in 7. Margin 0 on a 2-unit grid is not sound, so this only shows that the answers depend on the zone size; the sound version of the question is R13 |
| R10 | Two turn-capable cars, solver chooses the route (coarse zones K=1) | goal straight 1.89x; goal either exit 1.81x; without zones 1.95x |
| R11 | Final matrix, exact zones, spacing bands, strict witness check | table above |
| R12 | Repetition of R11 (3 variants) | 1.84x, 1.88x, 2.17x; identical outcomes |
| R13 | Finer zones for the queries without a plan (K=8, K=24) | see no-plan answers |
| R14 | More boxes only for c03 x c21 (16 and 24) | see no-plan answers |
| R15 | The five queries without a plan for a3k1 or a1k1, solved with configurations 2 to 4 of the priority list (12, 9 and 5 x 3.58 m) | 12 x 3.58 m: 5 of 9 have a plan; 9 x 3.58 m: 8 of 9 (not a1k1 on s111 c6); 5 x 3.58 m: all 9 |
| R16 | Repetition of R11 on Linux (six workers) | identical outcomes in all 66 pairs; 1.84x, 2.33x, 2.87x, 1.70x, 1.98x for a3k1, a3k4, a2k4, a1k1, a1k4 |
| R17 | The final matrix with a turn speed of 6 and 8 m/s (`turn_speed`), late turners go straight | see [Controller and Turn Speed](#controller-and-turn-speed) |

The variants of R1 to R7 are text edits of the generated `EnvModel.smv` (allowed sections by `NONEGO_ALLOWED_SECTIONS`,
the turn ban removed from `main.smv`, the goal replaced). Those of R1 and R3 that make every car free or fix all goals
to straight map onto the evaluator as `mode=choice,turners=<cars>,zones=none,lanes=raw` with `goal=straight` or
`goal=any` (`goal=any` frees every car, which is `turnany` of R1; the partial goals of R3 and R10 have no equivalent).
R2 and R5 to R7 and R10 have no exact equivalent in the tracked evaluator, whose `frozen` mode pins only the cars of
`turners`.

## Reproduction

Run from the repository root on Windows or Linux with the existing native library and bundled solver. Use a new
output directory.

```powershell
$pairs = 'c01:c03,c01:c21,c03:c23,c23:c21,c03:c21,c03:c03,c21:c21,s0:c03,s1:c21,s2:c21,s3:c03'

# Geometry tables (no solver; about 3.5 minutes in total, `sizes` takes about 2.5 of them)
python -m morty.junction_conflict_geometry lengths
python -m morty.junction_conflict_geometry spacing
python -m morty.junction_conflict_geometry conflicts
python -m morty.junction_conflict_geometry rules --rules same,route_straight
python -m morty.junction_conflict_geometry rules --rules same,route_straight,route_turn
python -m morty.junction_conflict_geometry rules --rules same,route_straight --zones $pairs --k 1
python -m morty.junction_conflict_geometry zones --max-k 4 --only $pairs
python -m morty.junction_conflict_geometry sizes --k 1 --only $pairs

# The final matrix (R11), about 20 minutes on one worker; the run of this document split the twelve queries over two
# workers. Without --variant the evaluator runs turn01 (cars 0, 1; K=1), turn0145 (cars 0, 1, 4, 5; K=4) and turnall
# (all approaching cars; K=4).
python -m morty.evaluate_turn_encodings --output tmp/turn_comparison --substeps `
    --variant a3k1=mode=static,turners=0+1,zones=1 --variant a3k4=mode=static,turners=0+1,zones=4 `
    --variant a2k4=mode=static,turners=0+1+4+5,zones=4 --variant a1k1=mode=static,turners=all,zones=1 `
    --variant a1k4=mode=static,turners=all,zones=4

# Re-check the witnesses of a finished run (each trace_<query>.txt lies next to its main_<query>.smv)
python -m morty.junction_conflict_geometry witness tmp/turn_comparison/a1k4/trace_s111_c1.txt --fractions 0.25,0.5,0.75

# Turn speed (R17): the same five variants with turn_speed=6 (or 8) appended to each, for example
python -m morty.evaluate_turn_encodings --output tmp/turn_speed_6 --substeps `
    --variant a1k4=mode=static,turners=all,zones=4,turn_speed=6

# Controller bench (highway_env; --synthetic needs no solver and no native library)
python -m morty.evaluate_turn_control --synthetic c03 c21 c01 --speed 6
python -m morty.evaluate_turn_control tmp/turn_speed_6/a1k4/trace_s110_c0.txt tmp/turn_speed_6/a1k4/trace_s111_c1.txt

# Python checks
python -m unittest morty.test_live_mode -k junction_geometry -k junction_zone -k junction_witness -k turn_evaluator `
    -k turn_control -k own_control_state -k junction_turn_speed -k frame_steering -k junction_model_connector `
    -k junction_exits -k cars_that_turned
```

Native tests (Linux; the build writes `lib/` and `bin/` of the source tree like the regular build; about four minutes
for a fresh build directory and one for the tests):

```bash
cmake -S . -B build-tests -DFLTK_BUILD_GL=OFF -DCMAKE_BUILD_TYPE=Release -DTESTING_ENABLED=ON -DENABLE_COVERAGE=OFF
cmake --build build-tests --target runTests --parallel 16
./bin/runTests --gtest_filter=-nuXmvTests.basicRun
```

The native library writes many `NOTE` lines; the results are the lines starting with `QUERY` and `SUMMARY` and the files
`summary.json`, `<variant>/trace_<query>.txt` and `<variant>/main_<query>.smv` in the output directory. The run fails
with an assertion if a witness of a zone variant has an overlap deeper than 0.1 m. Other variant options (`mode`,
`turners`, `zones`, `margin`, `sliver`, `zone_set`, `goal`, `lanes`, `turn_speed`) are explained at the top of
[evaluate_turn_encodings.py](evaluate_turn_encodings.py). To use the observations of another live run pass `--package`,
`--config` and `--queries` as for [evaluate_location_state.py](evaluate_location_state.py).

## Files

| File | Purpose |
|---|---|
| [evaluate_turn_encodings.py](evaluate_turn_encodings.py) | Builds the turn variants (static, choice, frozen), appends the zones, solves the queries with the persistent backend, checks every witness. |
| [junction_conflict_geometry.py](junction_conflict_geometry.py) | Connector geometry, overlap enumeration, rule coverage, zone tightness, vehicle-size check, spacing, witness and sub-step check. |
| [evaluate_turn_control.py](evaluate_turn_control.py) | Controller bench: morty.py's acceleration and pure-pursuit steering (start-section or own frame) with highway-env's kinematic vehicle on witnesses or synthetic drives. |
| [benchmarks/task_11_junction/](benchmarks/task_11_junction/README.md) | Fixture: observation blocks, generated package, expanded configuration, raw results of all rounds. |
| [interactive_testing.cpp](../src/interactive_testing.cpp) | Input mapping (`prepareInputForMortyUCD`): only the seclets of a car's allowed sections, position on a curved connector along the car's own lane. |
| [our_sample_test.cpp](../gtest/our_sample_test.cpp) | Native test `MortyLiveTests.Task11MapsTheCarsOwnRouteAndMeasuresTurnsAlongTheirLane`. |
| `test_live_mode.py` | Tests with the prefixes `test_junction_geometry`, `test_junction_zone`, `test_junction_witness`, `test_turn_evaluator`, `test_turn_control`, `test_own_control_state`, `test_frame_steering`, `test_junction_turn_speed`, `test_junction_model_connector_lengths`, `test_junction_exits` and `test_junction_recycling_detects_cars_that_turned`. |
