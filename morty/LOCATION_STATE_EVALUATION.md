# Compact Junction Location State

Date: 2026-12-17. Windows, bundled nuXmv 2.1.0 (`external/win32`), existing native library. The change is
template-only; no native rebuild is needed.

## Status

Three opt-in template parameters stop the task-11 model from carrying structure no vehicle can use:
`COMPACT_LOCATION_STATE`, `NONEGO_ALLOWED_SECTIONS` and `FINITE_LANE_COORDINATE`. The two flags default to `false`
and the map to empty in [EnvModel_Parameters.tpl](../src/templates/EnvModel_Parameters.tpl), so every other
task overlay still generates the same model as before. They are enabled in
[master_templates/task_11.tpl.json](master_templates/task_11.tpl.json).

On the eight-car model a full replan is about 5 to 6x cheaper at identical first witness depths, and closed-loop runs
with the compact model had no blind and no crashed steps. The limits of this evidence are listed under
[Adoption Gate and Open Items](#adoption-gate-and-open-items).

## Where the Time Goes

The profile, the complete ablation catalogue with all negative results, the model anatomy and the closed-loop
economics are in [JUNCTION_MC_PROFILE_AND_ABLATIONS.md](JUNCTION_MC_PROFILE_AND_ABLATIONS.md). In short:

Measured on the eight-car, 9x9 vehicle-size configuration of task 11, using the first full replan of a live run
(seed 110). The first cycle has no earlier plan to reuse; in the closed-loop runs below the shortcut hit in only 3 to
5 of 40 cycles, so most cycles are full replans as well.

Bounded model checking increments the depth until the goal is reachable. Depths 0 to 10 are unsatisfiable and took
10.7 s in total. Depth 11, the first satisfiable one, took 51 s: 82% of the 61.9 s query. Cost is therefore
dominated by the final satisfiable depth, and searching deeper than the minimal one is not cheaper.

Ablations on the generated `EnvModel.smv` (text edits of the model, same query; several solves ran in parallel,
so only the ranking is meaningful, not the exact ratios):

| Change | Result |
|---|---|
| Drop the 64 perpendicular-crossing invariants | 1.05x. Crossing checks are already factored. |
| Drop every vehicle-vehicle interaction | 3.5 s at the same satisfiable depth. Per-car dynamics are cheap. |
| Drop all same-seclet and same-route logic | 3.4x. A semantic relaxation, shown only to locate the cost. |
| Redundant invariants (dead-flag, route pins, explicit position bounds, global-progress chain) | At most 1.2x each. |
| Removing dead flags, route pruning, finite lane coordinate, each alone | At most 1.2x each. |
| Finite velocity and position types | Much slower; aborted. |
| Dead flags plus `same_seclet := FALSE` for cross-route pairs plus finite lane coordinate | 4x to 7x. Implemented. |

About 95% of the solve time is therefore spent on interactions between cars. The perpendicular crossings are a
small part of that (dropping them gains 1.05x), the same-seclet and same-route logic is a large part (3.4x), and no
single cheap tweak helped. In task 11 even cars only drive road 0 to 1 and odd cars only road 2 to 3, but the model
declared every section and connector flag for every car and quantified the pair logic over all pairs. Folding all of
that to constants at once was the first change that mattered.
Lane changes were not the hard part: a variant without lane changes was not faster (two of its three queries became
infeasible, so this evidence is weak).

## Implementation

All logic is in [EnvModel_Behavior_Nonego.tpl](../src/templates/EnvModel_Behavior_Nonego.tpl); the parameters and a
small helper block are in [EnvModel_Parameters.tpl](../src/templates/EnvModel_Parameters.tpl).

- `COMPACT_LOCATION_STATE`: a car's section flag exists only if the section is in the car's allowed set. A connector
  flag exists only if the connection is not certainly absent from the fixed road graph and both of its sections are
  allowed. All other flags are `DEFINE ... := 0`: no variable, no `next()` rule, no connector invariant or `TRANS`.
  For each pair of cars without an allowed section in common, `veh_i_and_veh_j_on_same_seclet` is `FALSE`, which makes
  their spacing, ordering and collision statements vacuous. Generation stops with an `#error` if
  `ALLOW_ZEROLENGTH_SECTIONS` is true, because the pruning argument was not analyzed for that mode.
- `NONEGO_ALLOWED_SECTIONS`: optional map from car id to the sections the car can ever occupy, in the nesting of
  `FIXED_SECTION_CONNECTORS`. Task 11 lists cars 0, 2, 4, 6 on sections 0 and 1 and cars 1, 3, 5, 7 on sections 2 and
  3, matching the goal and the recycling. Cars without an entry stay unrestricted. The map must be an explicit heap
  in the overlay: parameter strings cannot contain spaces, so macro-generated lists did not survive the cache lookup.
- `FINITE_LANE_COORDINATE`: with `UCD_COMPACT_ENCODING`, the lane coordinate is declared as
  `0 .. 2 * (NUM_TECHNICAL_LANES - 1)` instead of an unbounded integer with bounds (0 to 4 here).
  Finite velocity and position types were much slower, so they are not touched.

Effect on the generated eight-car model (default options versus the task-11 overlay):

| | Original | Compact |
|---|---:|---:|
| Statements (normalized) | 4,377 | 2,985 |
| File size | 958 KB | 676 KB |
| Section and connector flag variables | 128 | 24 |
| Lane coordinates | unbounded integer | `0 .. 4` |

The 1,524 statements that disappear are flag declarations (104), their `next()` rules (104, with 816 non-default case
branches), 88 connector invariants, 176 connector `TRANS` lines and the 16 same-seclet definitions that become
`FALSE` (the full breakdown is in [JUNCTION_MC_PROFILE_AND_ABLATIONS.md](JUNCTION_MC_PROFILE_AND_ABLATIONS.md#model-anatomy-original-eight-cars)). The pair statements themselves stay and are folded by nuXmv, which was as fast as deleting them. The
132 statements that appear only in the compact model are the 104 constant flag definitions, 16 `FALSE` pair
definitions, 8 finite lane declarations and 4 `ASSIGN` keywords that now precede a different first rule.

The implementation does not enable turns, change bounds or priorities, or add between-step collision protection.
A car observed outside its allowed sections has no initial state, so such a query is infeasible and the step is
blind, not unsafe.

## Validation

- Default output: with the new options at their defaults, the multiset of normalized statements (comments,
  whitespace and order ignored) of the generated model equals the one generated from the previous templates for every
  master overlay (tasks 0 to 11 and the 0-4 overlay).
- Six native tests ([our_sample_test.cpp](../gtest/our_sample_test.cpp)) cover the opt-in, dropped connections, the
  allowed sections, their being ignored without the option, the zero-length guard and the lane range. The native
  test target builds only on Unix; on Windows the 37 mirrored expectations were checked against the same template
  through the native library, and the tests themselves have not been run on Linux.
- Python tests: the overlay keys and the alternating allowed sets of task 11, and the evaluator's helpers
  (`python -m unittest morty.test_live_mode -k allowed_sections -k location_state`).
- Matched offline queries: outcome and first witness depth agree on all twelve queries (see below).
- Bidirectional projected witness replay: each witness from one model is pinned in the other model in a fresh nuXmv
  process (positions, velocities, lanes and section/connector identity for every step). All 24 replays are accepted.
  The evaluator also runs a negative control: a witness with an impossible acceleration injected must be rejected.
- Closed loop: three compact and two original runs with 40 cycles each (see below).

This is not a whole-model equivalence proof. The argument is that, for cars that start on their allowed sections,
the original model with the no-turn add-on cannot reach the pruned flags, and the folded statements are vacuous
exactly for the pairs that cannot share a seclet. The checks above support it but do not prove it.

## Matched-Query Results

Twelve observation blocks from two live runs of the original model (seed 110, cycles 0 to 2; seed 111, cycles 0 to 8),
all with the full eight-car goal and bound 40. Both models were generated from the same configuration by
[evaluate_location_state.py](evaluate_location_state.py) and solved one after another with the production persistent
backend, alternating which model goes first, on an otherwise idle machine. The first solve of each model includes the
persistent session startup. These are offline fixed-query measurements, not changing-observation sequences or
complete driving cycles.

| Query | First witness depth | Original | Compact | Speedup | Replays accepted |
|---|---:|---:|---:|---:|---|
| s110 c0 | 11 | 79.9 s | 9.1 s | 8.8x | both directions |
| s110 c1 | 10 | 40.1 s | 7.2 s | 5.5x | both directions |
| s110 c2 | 10 | 51.0 s | 8.0 s | 6.4x | both directions |
| s111 c0 | 12 | 80.2 s | 15.8 s | 5.1x | both directions |
| s111 c1 | 11 | 71.0 s | 11.9 s | 5.9x | both directions |
| s111 c2 | 10 | 38.7 s | 7.9 s | 4.9x | both directions |
| s111 c3 | 9 | 23.3 s | 5.7 s | 4.1x | both directions |
| s111 c4 | 9 | 28.7 s | 5.2 s | 5.6x | both directions |
| s111 c5 | 7 | 10.7 s | 1.8 s | 6.1x | both directions |
| s111 c6 | 8 | 18.4 s | 4.8 s | 3.8x | both directions |
| s111 c7 | 8 | 23.8 s | 3.3 s | 7.3x | both directions |
| s111 c8 | 7 | 8.9 s | 2.0 s | 4.5x | both directions |

The total falls from 474.8 s to 82.7 s (5.7x) and the median from 33.7 s to 6.5 s. Per-query speedups range from
3.8x to 8.8x. All twelve queries are satisfiable at the same first witness depth in both models, and all 24 witness
replays (twelve per direction) are accepted. The negative control was added to the evaluator after this run and
rejected the injected acceleration on two of these queries. A solo profile of the first query outside the evaluator
gave 61.9 s for the original model (10.7 s unsatisfiable depths plus 51 s at depth 11) and 13.1 s for the compact
one (4.7x).

An earlier benchmark of the same twelve queries, run while several other solves were using the machine, gave 915 s
and 133 s (6.9x); the loaded timings are less reliable than the ones above.

## Closed-Loop Results

Live task-11 runs with eight cars, the persistent solver, shortcuts, junction recycling and 40 cycles each, on one
machine. "Original" is the same overlay with `COMPACT_LOCATION_STATE` and `FINITE_LANE_COORDINATE` set to `false`;
"Compact" is the overlay as committed. Times are the model-checking time per cycle. The compact runs were executed
three at a time and the original runs two at a time.

| Seed | Model | Wall | MC total | MC median | MC p90 | MC max | Shortcut hits | Blind | Crashed |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 110 | Original | 2,180 s | 2,030 s | 45.4 s | 76.2 s | 243.8 s | 5 | 0 | 0 |
| 110 | Compact | 446 s | 337 s | 8.1 s | 14.0 s | 22.9 s | 5 | 0 | 0 |
| 113 | Original | 1,631 s | 1,484 s | 34.0 s | 71.2 s | 84.6 s | 4 | 0 | 0 |
| 113 | Compact | 378 s | 260 s | 5.8 s | 11.1 s | 24.3 s | 5 | 0 | 0 |
| 112 | Compact | 445 s | 332 s | 8.0 s | 14.9 s | 18.3 s | 3 | 0 | 0 |

MC time falls by 5.7x to 6.0x in total and 5.6x to 5.9x in the median, matching the matched-query results. The
trajectories of the two models diverge after the first cycle (equivalent encodings choose different witnesses, and
the observation blocks differ from cycle 1 on), so this compares timing and the blind/crash flags, not identical
scenarios. A median of 6 to 8 s per cycle is still far from the 100 ms target noted in the [README](README.md).

## Reproduction

Run from the repository root with the existing native library and bundled solver. The queries are observation
blocks (`-- INIT CONSTRAINTS` to `-- EO INIT CONSTRAINTS`) copied from the `main.smv` that a live task-11 run
generated in each cycle, one file per cycle. The package is the generated package of the same configuration; it
supplies `main.smv` with the task add-ons and the planner translation. The config is the expanded
`morty/envmodel_config.json` of that run.

```powershell
python -m morty.evaluate_location_state `
  --package <run>\examples\exp_config_vehlen=9_vehwidth=9 `
  --config <run>\morty\envmodel_config.json `
  --queries <blocks>\cycle_000.txt <blocks>\cycle_001.txt `
  --output tmp\location_state_comparison --replay
```

Use a new output directory. The evaluator generates the original and the compact model from the same configuration
(switching only the location-state options), solves every query with both under the production persistent
backend in alternating order, and with `--replay` pins each witness in the other model and runs the negative control.
It fails on a different outcome or first witness depth, on a rejected replay and on an accepted negative control. Its
summary lists model sizes, per-query times, the total and the median.

To use the compact model, keep the three keys in the task overlay and regenerate. To go back to the previous model,
set `COMPACT_LOCATION_STATE` and `FINITE_LANE_COORDINATE` to `false` there and regenerate;
`NONEGO_ALLOWED_SECTIONS` is then ignored.

## Adoption Gate and Open Items

The option stays enabled for task 11, but the following are not settled:

- The six native tests have not been run on Linux, where the gtest target builds.
- Closed-loop evidence is three 40-cycle runs of the compact model and two of the original. More held-out seeds,
  other vehicle-size configurations and more cars should be run before treating this as final. Only the 9x9
  configuration is covered by the matched offline queries.
- The pruning relies on each car staying on its road. Allowing turns means revisiting
  `NONEGO_ALLOWED_SECTIONS`, the dropped turn connectors and the add-on that forbids turning; an offline evaluation of
  bounding-box collision zones for the two turns, with the measured cost and the remaining work, is in
  [JUNCTION_TURNING_EVALUATION.md](JUNCTION_TURNING_EVALUATION.md).
- Solve times are noisy (about 20% between repetitions) and slow down sharply when several solver processes run at
  once; only comparisons at the same load are meaningful.
- Most of the remaining solve time is the final satisfiable depth: 10.2 of 13.1 s in the solo profile of the first
  cycle, with the unsatisfiable depths taking 2.8 s. The compact model was not ablated again, so it is unknown which
  constraints dominate now; before the change it was the interactions between cars on the same road (with all car
  interactions removed the original query took 3.5 s instead of 61.9 s).
- Equivalence is argued, not proven. A formal check was not done. A candidate is an nuXmv miter of one transition step
  of both models under the conformance invariant (every car on a seclet of its allowed sections), analogous to the
  collision-relation miter of [CROSSING_ENCODING_EVALUATION.md](CROSSING_ENCODING_EVALUATION.md).
- The negative control of the evaluator (an injected impossible acceleration must be rejected) ran on two queries only,
  because it was added after the twelve-query run.
- Closed-loop safety was judged by the blind and crashed step counts only (all zero). The minimum vehicle clearance,
  which the crossing evaluation named as an adoption criterion, was not compared between the two models.

## Implementation Notes and Pitfalls

### What the templates do

- [EnvModel_Parameters.tpl](../src/templates/EnvModel_Parameters.tpl): the three parameters (all with the one-line
  `defaultValue` or `defaultValueString` form), and a helper block that runs `ConvenienceVars2` over
  `NONEGO_ALLOWED_SECTIONS` and then sets `nonego_may_use_sec_<car>_<sec>` to 1 unless the car has an entry that lacks
  the section.
- [EnvModel_Behavior_Nonego.tpl](../src/templates/EnvModel_Behavior_Nonego.tpl), top of the file: the `#error` guard
  and three families of script variables. `nonego_on_sec_alive_<i>_<sec>` is the may-use value;
  `nonego_con_alive_<i>_<sec>_<sec2>` is true if the sections differ, the connection is not certainly absent from the
  road graph and both sections are usable; `nonego_pair_shares_<i>_<j>` is true if the two cars have a usable section
  in common.
- Flag declarations: three sibling `.if` blocks emit `VAR` for live flags and `DEFINE ... := 0` for dead ones. The
  invariants that tie a flag to `on_straight_section` and `traversion_from/to` stay for dead flags too, so a car can
  never be observed on a dead section or connector: the query has no initial state (a blind step, not an unsafe one).
- The `next()` rule of a section flag is emitted only for live flags, and the connector `next()` rules, the speed and
  lane `TRANS` rules and the lane `INVAR` are gated on `nonego_con_alive`.
- `veh_i_and_veh_j_on_same_seclet` is the original integer comparison for pairs that share a section and `FALSE`
  otherwise. This `.if` pair sits inside the `j` loop, which needed one more star (see below).
- With `FINITE_LANE_COORDINATE` the declaration becomes `0 .. 2 * (NUM_TECHNICAL_LANES - 1)` (0 to 4 for the three
  lanes of task 11, 0 to 22 for the compact-UCD fixture of the native tests). It needs `UCD_COMPACT_ENCODING`.
- The task add-on mentions the turn flags (`INVAR ... is_traversing_from_sec_0_to_sec_3 = 0 ...`). In the compact model
  they are constants, so the add-on still compiles and holds trivially.
- Generated models of other tasks differ from before only in comment lines (2.2 to 2.9 KB: the "Found variable" markers
  of the new parameters and the new template comments); their normalized statements are identical.
- Model cache: cached `EnvModel.smv` files are matched by those marker lines, and `retrievePathOfCachedEnvModel` in
  [interactive_testing.cpp](../src/interactive_testing.cpp) states that parameters that were never cached cannot be
  detected (a TODO there warns of false positives). Changed template files do invalidate the cache
  (`isCacheUpToDateWithTemplates`), but if a stale model is suspected after switching the options, delete the cached
  model folders under `examples/tmp`.
- Line references change with edits; search for `nonego_con_alive`, `nonego_pair_shares` and `COMPACT_LOCATION_STATE`.

### Template-language pitfalls (vfmacro)

These were established by probing the native library with small scripts:

- **Star counts decide the evaluation order.** A higher star count is evaluated earlier, and for equal counts the
  innermost block goes first. A block that uses loop variables such as `[i]` or `[j]` must therefore have strictly
  fewer stars than the enclosing `.for` loops, otherwise its condition is evaluated before the variables are
  substituted and the block silently expands to nothing. Probe:
  `@{ @{ @{ v[a][b] }@.if[@{[a] != [b]}@.eval] }@*.for[[b], 0, 1] }@**.for[[a], 0, 1]` gives `v01 v10`, but with all
  star counts equal the result is empty. This is why the `j` loop of the same-seclet
  definitions went from zero to one star. Generation does not fail: it just loses statements, so compare the output
  statement by statement after every such edit.
- **`@( )@` inside an `.if` body is a branch (then and else), not a heap element.** Heap lists therefore cannot be
  built with it inside `.if` bodies.
- **String parameters must not contain whitespace.** `defaultValueString` reports `Value of string variable ...
  contains spaces, which is forbidden. (The caching regex cannot handle it. TODO: Fix!)` (see the top of
  `EnvModel_Parameters.tpl`). The cache lookup in `src/interactive_testing.cpp` parses the
  `-- Found variable X with value Y during generation of EnvModel` comment lines with `(\S*)`. A value generated by a
  macro loop over `NONEGOS` produced exactly this error; with all spaces removed it produced no error but still an
  unrestricted model (3,609 statements instead of 2,985), presumably because the unexpanded macro text is stored
  instead of a heap. The overlay therefore uses an explicit space-free heap, and cars beyond the listed ones stay
  unrestricted.
- **Keep the one-line `defaultValue` / `defaultValueString` form** for every new parameter: the comment above those
  methods says the exact formulation is used by the caching regex.
- **`ConvenienceVars2` requires a plural parameter name.** It strips the final character to name the per-key
  variables, so `NONEGO_ALLOWED_SECTIONS` creates `nonego_allowed_section_<car>` (lists) for the listed cars only.
  `.isScriptVarDeclared` is false for unlisted cars, `.contains[[sec]]` tests list membership, and
  `.setScriptVar[name, force]` is used where the variable may already exist.
- **Connector maps and `certainly_no_successor`.** `writeConnectorsMap`
  ([script.h](../include/vfmacro/script.h)) marks all sections as certainly no successor of a listed section if the
  number of listed successors equals `MAXOUTGOINGCONNECTIONS`; listed successors (the value -1 is ignored but counts)
  become certain successors; unlisted sections stay possible. For task 11 (`MAXOUTGOINGCONNECTIONS` 2) this makes all
  connectors from sections 1 and 3, 0 to 2 and 2 to 0 certainly absent. The native test fixtures list one successor per
  section, so they need `@MAXOUTGOINGCONNECTIONS=1;`, and `@ALLOW_ZEROLENGTH_SECTIONS=false;` because the parameter
  default is true (the central config sets it to false).
- The `Found variable` marker comments in the generated model are also how cached models are matched against a
  configuration; a new parameter whose marker line does not follow that format would break the cache lookup.

### Native code that depends on the location flags

- `postprocessTrace` in [static_helper.cpp](../src/static_helper.cpp) derives `on_straight_section`,
  `traversion_from/to` and `on_lane` for every state from the values of `is_on_sec_*`, `is_traversing_from_sec_*_to_sec_*`
  and `lane_b*`, and only reacts to flags with value 1. Constant-0 flags never set a seclet and live flags are still
  variables, so plan extraction is unaffected. A live flag turned into a `DEFINE` would need that to be re-checked.
- [interactive_testing.cpp](../src/interactive_testing.cpp) maps observations to the `INIT on_straight_section` and
  `INIT traversion_from` lines, and the penalty for seclets not reachable from the last plan uses the derived
  variables, not the flags. The mapping skipped the turn connectors 0 to 3 and 2 to 1 for task 11 by hard-coded ids
  (a `TODO` there asked for route-aware mapping), which agreed with the allowed sections.
- Consequence for turns: three places must change together, the add-on `UCD_ADDONS`, the allowed sections and the
  hard-coded skip in the observation mapping. The offline turn evaluation
  ([JUNCTION_TURNING_EVALUATION.md](JUNCTION_TURNING_EVALUATION.md)) adds two more: the mapped position on a connector
  is the arclength of the centre line, and the template's connector lengths of the turns are mirrored by lane. Since
  2026-12-22 the mapping follows each car's allowed sections instead of the hard-coded skip and measures along the
  car's own lane, and the template's lane order is fixed; the add-on and the allowed sections still keep every car
  straight.

### The equivalence argument in detail

Per car the model has 12 ordered connector flags and 4 section flags. For task 11:

- 8 connector flags per car are absent from the road graph itself: all six from sections 1 and 3, plus 0 to 2 and 2 to 0.
  Their entry conditions contain `outgoing_connection_k_of_section_s = target`, which is statically false, so for a
  car that starts on an existing seclet they can never become 1 in the original model either (64 flags for 8 cars).
- Of the four connectors the graph has (0 to 1, 0 to 3, 2 to 1, 2 to 3), the allowed sections keep one per car: 0 to 1
  for even and 2 to 3 for odd cars. Per car, three more connector flags are dead (11 in total, 88 for 8 cars; 24 of them
  depend on the allowed sets), and so are two section flags (16 in total). Live: 8 connector flags and 16 section flags.
- In the original model with the add-on, a car that starts on an allowed seclet stays on allowed seclets. The seclets
  of an even car are section 0, connector 0 to 1 and section 1 (odd cars: 2, 2 to 3 and 3). The only way out of that
  set is a turn connector (0 to 3 or 2 to 1), which the add-on forbids with
  `INVAR is_traversing_from_sec_0_to_sec_3 = 0 & is_traversing_from_sec_2_to_sec_1 = 0`; section 1 and 3 have no
  successors, and no other connector exists in the graph. Hence the pruned flags are 0 in every reachable state and
  replacing them by `0` does not change the reachable behavior.
- Two cars whose allowed sections are disjoint have disjoint seclets (a connector belongs to a pair of sections of
  its own car), so `veh_i_and_veh_j_on_same_seclet` is false in every reachable state, and `FALSE` is equivalent there.
- The original model admits initial states outside the allowed sets (for example an even car on the other road); the
  compact model has none. This is the intended failure mode (a blind step) and the one real difference.
- The compact model removes the turn connectors even if the add-on is removed from the overlay.

The text-edit ablations support the speed argument: folding only what the graph proves (`deadgraph`) gained 1.17x, and
folding everything but 0 to 1 and 2 to 3 (`deadremove`) 1.20x. The gain comes from the pair pruning that the allowed
sets enable, together with the folding.

### Tests

- Six native tests in [our_sample_test.cpp](../gtest/our_sample_test.cpp), after
  `FactoredCrossingDefinesExcludedLaneCasesAsFalse`: `CompactLocationStateIsOptIn`,
  `CompactLocationStateDropsConnectionsAbsentFromTheRoadGraph`, `NonegoAllowedSectionsKeepVehiclesOnTheirRoads`,
  `NonegoAllowedSectionsAreIgnoredWithoutCompactLocationState`, `CompactLocationStateRequiresNoZeroLengthSections` and
  `FiniteLaneCoordinateUsesTheTechnicalLaneRange`, with the helpers `withoutWhitespace`, `compact_location_settings`
  and `alternating_allowed_sections`. They compare generated text, like the neighbouring tests.
- Two Python tests in [test_live_mode.py](test_live_mode.py): the overlay keys and the alternating allowed sets, and the
  evaluator's helpers.
- The six native tests were not run. On Windows the same 37 expectations were checked against the template with the
  native library, and the test code was syntax-checked against a gtest shim with MSVC (`cl /Zs`).

### The evaluator

[evaluate_location_state.py](evaluate_location_state.py) generates both models with `expandScript` from the expanded
config (scalars as `@KEY=value;` assignments with eleven stars so they run first, heap-valued keys such as
`NONEGO_ALLOWED_SECTIONS` through `stringToHeap`), switching only the two location-state options. It has its own trace
reader because the shared one in [evaluate_smv_encodings.py](evaluate_smv_encodings.py) assumes the 12 lane bits of
task 7. The goal is task-11 specific (`full_goal`). A `--bound` option overrides `BMC_CNT`.
