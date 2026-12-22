### Driving-only mode
Rebuild the native library after updating, then run:

```bash
cmake --build build --target runTests --parallel
python3 -m morty.morty --live
```

With `UCD_MC_SELECTION: "all"` in the template, `--live` keeps the configured model-checking algorithms, bounds, priorities, driving dynamics,
pure-pursuit formulas, and optional shortcut checks. It disables visualization, video, plots,
archives, experiment statistics, diagnostic logging, and the extra `FALSE`-specification debug
solve. Warnings and errors remain enabled. The active template instead uses the recommended
`priority` selection described below, which is also available in ordinary experiment mode.

To record a run with the same selective planner and persistent solver, keep the same template
and starting seed and use, for example (`--force` deletes existing results, including snapshots):

```bash
python3 -m morty.morty --force -n 1 --record_video
```

### Central Config and Task Overrides

Select the task with `#TEMPLATE.!UCD_TASK` in
[envmodel_config.tpl.json](envmodel_config.tpl.json), for example `task_4.tpl.json`.
Python and the native workflow load the central config, then its task ancestors,
then the selected leaf. A task file may name its parent using top-level `EXTENDS`;
an empty or missing `EXTENDS` means the central config is its parent. Names are
filenames within `master_templates`, not paths. Missing files and cycles are errors.
Tasks 0-4 extend [master_templates/task_0-4.tpl.json](master_templates/task_0-4.tpl.json),
and each leaf supplies its own `UCD_EXP_NUM` for existing task-specific behavior.
Source files are never rewritten. Rebuild the native library after updating the loader.

#### Junction Recycling

Task 11 uses `UCD_JUNCTION_RECYCLE_JUNCTION_MARGIN` as the stopping margin before
the end of the source section, in meters. It may be negative; the default is
`5.0`. `UCD_JUNCTION_RECYCLE_PREFERRED_OFFSET` is the desired distance in meters
before that section's end, with a default of `20.0`. Negative values prefer a
position past the section end; stopping and collision constraints still limit
the actual spawn position. Both settings apply to the initial wave and
subsequent recycling. A vehicle has crossed the junction once it is beyond the
start of one of its exits, which follow `NONEGO_ALLOWED_SECTIONS` (see
[Compact Junction Location State](#compact-junction-location-state)): a car whose
sections are 0 and 3 is recycled after its right turn, a car without an entry after
either exit.

#### Single Central Template

To keep the complete configuration in the central file, set the selector to an
empty string and put the experiment number there as well:

```json
"!UCD_TASK": "",
"!UCD_EXP_NUM": 11
```

These are fields inside `#TEMPLATE`, not a complete template. `UCD_EXP_NUM` must
be a nonnegative integer and is still required by the Morty driver: it selects
the existing task-specific Python and native behavior, including add-ons.
Empty `UCD_TASK` disables task-file selection, not that behavior.

Put every required road layout, vehicle setting, priority, and other task-specific
value, including `SPEC` and `UCD_SUCCESS_CONDITION`, directly in the central `#TEMPLATE`. To migrate an existing task, copy the
desired values from its ancestors and leaf, in that order, into the central file;
the leaf's value wins when a field occurs more than once. Keep only one version of
each normalized parameter name. Edit those central values thereafter; changes to
task files will have no effect. Switching to a filename re-enables inheritance and
may override unmarked central fields.

In this mode neither loader opens, selects, or validates files in
`master_templates`, even when matching, malformed, or conflicting files exist.
Central validation still applies: for UCD configs leading `!` markers are stripped,
duplicate normalized names and invalid `UCD_EXP_NUM` values are errors, and final
fields may be edited directly in the central file. Use `"UCD_TASK": ""` without
the marker for non-UCD configs. Source files are not changed by loading.

Do not omit `UCD_TASK` to request this mode: an absent selector enables the legacy
numeric lookup described below. An empty string is the only explicit opt-out;
other non-filename values are errors. With `--detailed_archive`, the source snapshot
contains only the central template. Flattened archives and isolated evaluation
templates retain the empty selector, so they remain central-only even if task files
are later placed next to them.

#### Task Goals

Each task leaf supplies `SPEC` as a nuXmv invariant formula using the normal
`#{ ... }#` template syntax. The template's script macros expand vehicle counts,
distance scaling, and velocity scaling separately for each generated configuration.
For example, task 4's goal is defined in
[master_templates/task_4.tpl.json](master_templates/task_4.tpl.json). A central-only
configuration must provide its own `SPEC`; leaving the central placeholder in use
is an error. Shortcut planning temporarily replaces the expanded invariant and
restores the original goal for each configuration when needed.

For temporal goals, set `!LTL_MODE` to `true` in the central template and write
an LTL formula in `SPEC`, for example `#{ G(env.veh___609___.v >= 0) }#`.
The generated property and solver command then use `LTLSPEC`. Existing task
goals are invariant formulas: switching modes alone does not turn them into
equivalent LTL safety properties, so add the appropriate temporal operators to
`SPEC`. LTL shortcuts use `G !(waypoint)` and restore the original temporal goal.
The persistent solver currently optimizes invariants only; LTL queries fall back
to the native solver even when `UCD_PERSISTENT_SOLVER` is enabled. Bounded LTL
shortcuts use the configured BMC bound and slack.

Changing `SPEC` does not automatically change `UCD_SUCCESS_CONDITION`, so keep
the two consistent when customizing a goal.

#### Task Add-ons

`UCD_ADDONS` is an optional string of nuXmv statements inserted into `main.smv`
before each planning query. It may contain `INIT`, `INVAR`, `TRANS`, and other
statements valid in `MODULE main`, as well as VFM script macros. For example:

```json
"UCD_ADDONS": "@{INVAR env.veh___6[i]9___.v >= @{UCD_JUNCTION_MIN_SPEED}@.eval[0];\n}@*.for[[i], 0, @{NONEGOS - 1}@.eval[0]]",
"UCD_JUNCTION_MIN_SPEED": 0
```

The native input-preparation step expands the string separately for each
generated configuration, using its generated configuration keys such as
`NONEGOS` and `DISTANCESCALING`. Sweep variables must first be exposed as
configuration keys. Raw SMV positions and speeds use model units; convert
physical values with the configured scaling. `UCD_JUNCTION_MIN_SPEED` is in
model velocity units. Only use trusted templates: VFM scripts can invoke
operations beyond expression evaluation. Avoid the reserved model markers
`--ADDONS` and `--EO-ADDONS` inside the string.

The field follows normal whole-field inheritance and final-marker rules, and
is retained in source and merged detailed archives. An absent or empty field
means no add-ons; it replaces any stale add-ons from a cached model. Tasks
7-11 contain their previous constraints in their task files. For an older
central-only template, copy the appropriate `UCD_ADDONS` and any referenced
parameters into the central file; `UCD_EXP_NUM` alone no longer supplies them.
`UCD_EXP_NUM` still controls other task-specific behavior. Rebuild the native
library after updating.

#### Success Conditions

`UCD_SUCCESS_CONDITION` is a plain VFM expression, not a `#{ ... }#` nuXmv
formula or an `@{ ... }@` script. It is evaluated after the current observations
are collected and must return `0` or `1`. For example:

```json
"UCD_SUCCESS_CONDITION": "veh_0.v < veh_1.v"
```

`NONEGOS` is the number of vehicles. `veh_0.x`, `veh_0.y`, and `veh_0.v`
refer to the first vehicle's longitudinal position, lateral position, and signed
velocity in its section frame, in meters and meters per second. Corresponding
indexed arrays `veh_x`, `veh_y`, and `veh_v` allow loops; for example,
`veh_x[0]` and `veh_0.x` have the same value. Arrays contain exactly `NONEGOS`
values, with valid vehicle indices from `0` through `NONEGOS - 1`; there is no
extra trailing value.

To expose more Python values, edit `success_condition_variables` in
[morty_helper.py](morty_helper.py): add a numeric scalar to `scalars`, or add a
sequence of one value per vehicle to `vehicles`. A field named `heading`, for
example, becomes both `veh_heading[i]` and `veh_0.heading`. For a new observation,
also add it to the arguments of `success_condition_variables` and
`evaluate_success_condition`, forward it between them, and pass it from the
success-condition call in [morty.py](morty.py). Values must be finite VFM floats.
For each fixed section ID, `fixed_section_<id>.source.x` and `fixed_section_<id>.source.y`
give its source coordinates in meters, and `fixed_section_<id>.angle` gives its angle
in radians. For example, `fixed_section_2.source.x > 0` refers to section ID 2, not
the third vehicle. These values come from the fixed-section configuration; they
are absent when that section has no fixed frame and do not describe dynamically
generated geometry.

Expressions can use VFM operations, assignments, arrays, and loops. For example,
all actual vehicles stopped can be written as
`@i = 0; @ok = 1; while(i < NONEGOS) { @ok = ok && veh_v[i] < 1; @i = i + 1 }; ok`.
Use bounded loops and trusted configuration files. VFM evaluates using float
precision; choose tolerances accordingly. Invalid expressions, undeclared variable
reads, non-finite inputs, and results other than `0` or `1` stop the run with an
error. Errors in branches that are not evaluated cannot be detected until reached.
The model checker's `FINISHED` result remains an independent success path.

Each task supplies its own condition. When using a single central template, set
`UCD_SUCCESS_CONDITION` there as well as `SPEC`; the central placeholder is an
error. Detailed archives retain both source and merged expressions. Rebuild the
native library after updating; the checked evaluator is required in both live and
regular modes. Checked evaluation requires Failable diagnostics to be enabled;
builds with `CUT_OUT_ALL_DEBUG_OUTPUT_FOR_RELEASE` cannot evaluate these expressions.

For legacy configs without `UCD_TASK`, `UCD_EXP_NUM` still selects an exact task
file or one matching inclusive range. Overlapping matching ranges and reversed
ranges are errors; without a match only central settings are used.
To use the current leaf files with a legacy config, its central `UCD_EXP_NUM`
must not be final because each leaf now declares that field. Prefer `UCD_TASK`
for new configurations.

The central config owns shared macros, formulas, paths, run/solver settings, and
generic road and visualization defaults. Task files contain only task-specific
differences: layout, lane/vehicle counts, model tuning, ranges/priorities, and
framing. Overrides replace whole field values, not individual array elements or
parts of formula strings. Each task file contains a partial `#TEMPLATE` or
`!#TEMPLATE` object and cannot change `UCD_TASK`; matching values need not be repeated.
Task fields take precedence, so edit the task file when changing an overridden
value. Files in this folder are no longer standalone configurations.

Changing `UCD_START_SEED`, `UCD_STEPS_PER_RUN`, or the solver policy in the central
config now applies to every task. The currently selected task-11 configuration
was preserved during the split, including its 900-by-900 window. Tasks 4 and 10
also inherit these shared run settings instead of using older implicit defaults.
Evaluation tools resolve overlays before creating isolated trial configs, and
generated configs and archived templates capture the effective configuration.
Standalone archived templates omit nonempty `UCD_TASK` selectors; explicit empty
selectors are retained to preserve central-only mode.
With `--detailed_archive`, each run also stores the original central template and
the selected task inheritance chain under `source_config/` in its archive. These
files retain their original contents and can be loaded together independently.
The archive root also contains `merged_config.tpl.json`: the effective template
before macro expansion, with `UCD_TASK` set to `""`. It includes inherited fields
and can be used without the task files, even if other task files are present.
As with any template, referenced model files and other external paths are still needed.

#### Final UCD Parameters

When the central `#TEMPLATE` has `"UCD": true`, prefix a parameter name with
`!` to forbid descendant overrides. For example, replace the central seed field with:

```json
"!UCD_START_SEED": 115
```

Python and the native workflow remove the leading marker before using the
configuration. Except in central-only mode, no `.tpl.json` task template in `master_templates/` may
redeclare that parameter, whether it is selected or not, even with the same value
or a `!` prefix; an error names the parameter and source files and stops the run.
Unmarked central parameters remain overridable.
Central parameters that no current task template redeclares are marked final,
including shared macros, run settings, paths, and the task selector. You can still
change their values directly in the central file; `!` only prohibits task overrides.

Normalization and the task-file check run even without a matching task template or
task selector, except that an explicitly empty `UCD_TASK` skips the task-file check.
`"!UCD": true` also enables this UCD-only preprocessing. Markers in task parameter
names are stripped too; a final task parameter cannot be redeclared by any direct
or indirect descendant, even in an unselected task file or with the same value.
Defining both `PARAMETER` and `!PARAMETER`, empty names, or repeated `!!` markers
is an error. Only parameter names are normalized: `!` in string values or formulas
is untouched. Source JSON files retain their markers; effective, generated and
archived configurations use ordinary names. Non-UCD configs are not normalized.

Final `#` formulas are also checked by value. For each task file with its own `#`
formulas, Python evaluates the inherited formulas with and without the task's
formulas via the native VFM script interface (`lib/libvfm.so`), in template
preprocessing order. Every variable passed as `@name` in a final non-function
formula of an ancestor must keep its scalar value or the NaN-terminated array it
points to; for example, a task adding `"#117": "range(@maxaccel, 3, 4);"` is rejected
if `range(@maxaccel, 3, 3);` is final. Temporary rewrites that restore the value
are allowed. Functions defined by final formulas are protected by name only.
Scratch variables set in function bodies, such as `i`, are not checked.

#### Final UCD Templates

In a UCD config, write `"!#TEMPLATE"` instead of `"#TEMPLATE"` to prohibit
other files from extending that template. The template can still extend a
non-final parent and can be selected and edited directly. For example:

```json
{
  "EXTENDS": "task_0-4.tpl.json",
  "!#TEMPLATE": { "UCD_EXP_NUM": 4 }
}
```

Python and native loading check all `.tpl.json` files in `master_templates/`,
including unselected and custom-named files, for extensions of a final task.
A final central template cannot have task files extending it. As with individual
final-field checks, `UCD_TASK: ""` skips all task-file checks for a standalone
central template. Defining both `#TEMPLATE` and `!#TEMPLATE` in one file is an
error. The marker is removed from effective configurations and retained in source
archives. The individual task files 0-11 are final; their shared `task_0-4`
parent remains extendable. To extend an individual task, first remove its marker.

Task-specific framing is configured in the central/task `#TEMPLATE` fields,
not on the command line.
`UCD_VISU_ZOOM_TO_ROADS` selects both the target and zoom: positive values frame the
generated road background; negative values frame the cars using the absolute value
as the zoom factor. A magnitude of 1 fits, above 1 zooms in, and below 1 zooms out
around the target's center. Zero and non-finite values are invalid. Before a road
background is loaded, positive values fall back to fitting the cars at zoom 1.
The former `--zoom_to_roads` / `--zoom-to-roads` and `--fit_roads` / `--fit-roads`
options have been removed; there is no CLI override.

| Template Key | Task 11 Override | Shared Default |
| --- | --- | --- |
| `UCD_VISU_ZOOM_TO_ROADS` | `4.0` | `-1.0` |
| `UCD_VISU_SCREEN_WIDTH` | `900` | `1500` |
| `UCD_VISU_SCREEN_HEIGHT` | `900` | `200` |
| `UCD_VISU_CAMERA_PADDING_M` | `30.0` | `2.0` |
| `UCD_VISU_CAMERA_TRANSITION_HOLD_FRAMES` | `20` | `20` |
| `UCD_VISU_CAMERA_TRANSITION_ALPHA` | `0.01` | `0.01` |

Task 7 uses a camera padding of `2.0` meters. Task 11 overrides the shared
padding and inherits the transition values; the table shows their effective values.

Dimensions must be positive integers (pixels), padding must be finite and
nonnegative (meters), hold frames must be a nonnegative integer, and alpha must be
in `(0, 1]`. Padding and transitions apply to both framing targets. Hold frames
count camera updates, not planning cycles. These settings apply to windows,
recordings, and snapshots without changing the simulation or planner.

### Configuration Placement Rule

UCD parameters that affect the outcome of a run belong in `#TEMPLATE` in
[envmodel_config.tpl.json](envmodel_config.tpl.json). Operational and
visualization-only controls belong in `morty.py` command-line options instead.
The exception is visualization settings tied to the task, such as framing,
dimensions, padding, and camera transitions: these belong in the template with
the `UCD_VISU_` prefix. Keep task-only differences in
[master_templates](master_templates), inheriting shared settings from the central config. Do not introduce CLI overrides
or a CLI/template precedence hierarchy for template-owned parameters.

Videos are written under `<generated_path>/videos` as `vid_<run ID>`, with `_crashed` and/or
`_blind<n>` inserted for runs with crashed or blind steps (`_interrupted` for an aborted run).
Only the files recorded by that run are renamed. Run IDs restart with `--press`, so videos of earlier
batches stay in the folder; a same-named one is replaced. To reproduce a single run, set
`UCD_START_SEED` to its seed (shown in the status strip and in `results.txt`) and use `-n 1`.

Each `results.txt` line ends with `[<n> blind; |<cycle>|...|]`, one entry per planning cycle: the
selected configuration's priority index, or `X` if no configuration found a plan. A model-checking
query that hits the 300-second limit (live and selective queries, including the persistent solver)
counts as "no plan", but it is reported: a warning names the configuration, a blind cycle prints
`No CEX found (<n> MC queries timed out)` and is logged as `T` instead of `X`, and runs with
timeouts add `<n> MC timeouts;` after the blind count. The live native job signals a timeout with
an `mc_timeout.txt` marker in the configuration's work folder.
Selective queries use the live native planning
backend in both modes; regular mode still produces visualization and diagnostic outputs. Its
per-configuration nuXmv runtime plots have missing samples for selective queries, since the live
backend and persistent solver do not write the regular runtime log. Selective queries also do not
populate `morty_mc_results.txt`. Detailed archives from selective runs are not supported by
`--dryrun`; shortcut decisions and skipped configurations cannot be reliably reconstructed from
those archives.

Each run reseeds the simulator from its seed, starts fresh persistent-solver sessions, and
removes the previous run's working traces and stored plans (`debug_trace_array.txt`,
`future_point_*.txt`), so a seed's result does not depend on earlier runs or rejected attempts.
Windows, snapshots, and video do not change planning inputs. Query order is timing-independent
for `all`, and for `priority` with `UCD_USE_SHORTCUT: false` or a positive
`UCD_SHORTCUT_PROBE_POINTS`. `adaptive` selection and the cost-gated legacy shortcut probe
(`UCD_SHORTCUT_PROBE_POINTS: 0`) use measured query times, so the same seed can then produce
different results. Identical results also require the same configuration, native and solver
versions, and no solver timeouts.

Videos include intermediate simulation frames. When the status strip is visible, the frame labeled
`MC idle - cycle complete` is captured after junction vehicle recycling, at the same cycle boundary
as the live PDF snapshot. Earlier frames labeled `Stepping simulation` show that cycle in progress.

Regular mode shows the simulation window unless `--headless` is given; there, `--force_head` only
makes this explicit and keeps the regular, recordable window. With `--live`, it opens the viewer
as an exception to the headless default:

```bash
python3 -m morty.morty --live --force_head
```

Vehicles use the parking car image by default. Add `--legacy_car_boxes` (alias
`--legacy-car-boxes`) to use the original box rendering instead.
Cars use the same repeating color palette as their planned-position boxes. Vehicle planning
and crash status colors are not shown in image mode. The choice also applies to recorded video
and snapshots. The former `--car_images` option has been removed.

Planned positions show both circles and translucent bounding boxes by default.
Use `--hide_planned_positions` to hide only the circles, or `--hide_planned_boxes`
(alias `--hide-planned-boxes`) to hide only the boxes. Combine both to hide both overlays.
The boxes are aligned with each vehicle's model section. Their dimensions come
from the selected solution's resolved `VEHICLE_LENGTH`
(meters) and `VEHICLE_WIDTH` (centimeters), not the simulated car image dimensions.
This applies to windows, videos, and snapshots; hidden overlays remain hidden.
Use `--planned_position_marker_size 5` (alias `--planned-position-marker-size`)
to set the circle radius in pixels (positive integer, default: `3`); box sizes
remain determined by the model.

Use `--vehicle_label_size 24` (alias `--vehicle-label-size`) to set the vehicle ID
font size in pixels (positive integer, default: `18`).

`--force_head` cannot be combined with `--headless`. Plain `--live` remains fully headless. The
live viewer shows the road, vehicles, and vehicle IDs, updating once per control cycle without a
frame-rate delay; regular windows also show intermediate simulation frames. Physics stepping is
unchanged. In live mode, trajectory overlays, debug plots, statistics, video, archives, and the
extra debug solve remain disabled. The window has a status strip: yellow means `MC pipeline running` (full plan or numbered shortcut attempt),
while gray identifies input preparation, road rendering, result processing, and simulation steps.
The MC label includes the native input/solver/output pipeline, not just nuXmv CPU time.
The strip also shows `Last cycle MC: ... ms`: the summed wall time of all yellow MC
calls in the most recently planned cycle, including unsuccessful shortcut/fallback
attempts. Grey phases, status painting, simulation stepping and image generation
are excluded. Persistent-solver queries use their yellow interval; the subsequent
grey output-processing call is excluded. This is not solver CPU time or total cycle time. Status
changes are painted before blocking calls; the scene itself pauses while planning. Plain headless
`--live` does not paint or maintain these status updates. Rendering adds overhead, and generating the road
background once on the first cycle can take tens of seconds; use plain `--live` for timing
without visualization costs. A working graphical display is required (for example, X11
forwarding when running remotely).

In selective planning (`priority` or `adaptive`), runtime PDFs sum measured MC query
wall time per configuration and cycle, including failed probes and fallback work.
Unqueried configurations remain gaps. Cumulative plots use the selected configuration's
time, not the cycle-wide sum shown in the banner. With `all` selection, plots retain
the native per-configuration nuXmv runtime measurements.

To save one PDF of the current simulation state per planning/control cycle, independently
of the viewer, use `--force_snapshots` in either mode:

```bash
python3 -m morty.morty --force_snapshots
python3 -m morty.morty --headless --force_snapshots
python3 -m morty.morty --live --force_snapshots
python3 -m morty.morty --live --force_snapshots --force_head
```

Files are saved under
`<generated_path>/snapshots/run_<run_id>_seed_<seed>/cycle_000001.pdf`, numbered from one.
Each PDF contains a single 1500-by-700-pixel simulation image, not vector artwork. Normal
cycles capture the state after stepping; cycles that terminate at the goal or because no
plan is available capture the final unstepped state instead. Seed-specific folders preserve
snapshots from runs excluded by the minimum-iteration threshold. Regular mode keeps its usual
window, video, plots, statistics, and archive behavior; live mode continues to omit those outputs.
Headless runs render offscreen and open no window; with `--live --force_head`, the snapshot
reuses the already rendered step. Live and headless regular runs without video skip intermediate
frames that nothing would show. This adds one PDF write per cycle
and the same one-time road-background generation cost as the viewer. Both offscreen
and visible snapshots include the same `Last cycle MC: ... ms` annotation for the
captured cycle, including terminal cycles that do not step the simulation.

Live runs retain the native library, launch configured models without artificial delays, reuse
prepared solver scripts and unchanged planner translations, and extract only the trajectory
prefix needed for control unless shortcut reuse requires the complete plan. The working
`debug_trace_array.txt` files are still needed to pass solver results to the controller; they
are overwritten, not archived. Future-point files are only produced when shortcuts are enabled.
Trace-variable lookups also avoid copying entire state dictionaries in both execution modes.
Parser dumps and GUI progress output are disabled, and cached debug files are not copied into
live working packages. Template metadata needed to validate the model cache is retained there.

Model generation and the initial planner translation are startup costs, not steady-state cycle
costs. Restart after changing the configuration or solver templates. Existing output-directory
checks still apply; choose `--press` or `--force` explicitly when reusing experiment paths.
`--live` rejects `--dryrun`, `--record_video`, and `--detailed_archive`.

On Linux, GNU `timeout` limits each solver process to the existing 300-second budget without a
global process-polling watchdog. This is an overhead-reduction mode, not a hard real-time
guarantee: solving the configured models can still exceed a few hundred milliseconds.

#### Run Configuration

Behavior settings belong in `#TEMPLATE` in [morty/envmodel_config.tpl.json](morty/envmodel_config.tpl.json),
including the starting seed. The number of runs is instead controlled by `--num_runs`
(or `-n`), which defaults to `100`. The active five-car task-7 template uses:

| Template Key | Recommended Value | Default When Absent |
|---|---|---|
| `UCD_MC_SELECTION` | `"priority"` | `"all"` |
| `UCD_START_SEED` | `0` | `0` |
| `UCD_STEPS_PER_RUN` | `300` | `300` |
| `UCD_HEADING_ADAPTATION` | `-0.5` (task 11: `0`, see `UCD_STEER_EVERY_FRAME`) | `-0.5` |
| `UCD_ALLOW_BLIND_STEPS` | `0` | `1` |
| `UCD_ALLOW_CRASHED_STEPS` | `0` | `1` |
| `UCD_MIN_ITERATIONS` | `0` | `2` |
| `UCD_SHORTCUT_BMC_SLACK` | `2` | absent: shortcuts use `BMC_CNT` |
| `UCD_SHORTCUT_PROBE_POINTS` | `3` | `0` (legacy cost-gated probe) |
| `UCD_PERSISTENT_SOLVER` | `true` | `false` |
| `UCD_ROUND_INPUTS` | `true` | `false` (truncate observed positions) |
| `UCD_SHIFT_TO_PLAN_LONG_POS` / `_LAT_POS` / `_VEL` | `0.0` | `0.0` (no shift) |
| `UCD_STEER_EVERY_FRAME` | `true` for task 11 (the central config: `false`) | `false` (steering held for the policy step) |

The three keys before `UCD_ROUND_INPUTS` require `priority` or `adaptive` selection. `UCD_SHORTCUT_BMC_SLACK` bounds a
shortcut to waypoint `p` (which lies `p + 1` steps ahead) to `p + 1 + slack` BMC steps instead of
`BMC_CNT`, so a missed shortcut fails in ~one step instead of a full-depth search.
`UCD_SHORTCUT_PROBE_POINTS` first probes the next waypoints of the current plan (best eligible
and current plan configuration) before any full replanning. `UCD_PERSISTENT_SOLVER` keeps one
interactive nuXmv process per configuration within a run (model parsed and encoded once); sessions
are closed before the next seed. The per-cycle
observations are passed as frozen-variable constraints inside the checked property, see
[persistent_solver.py](persistent_solver.py). Unsupported model layouts fall back to the
per-query process. `UCD_ROUND_INPUTS` rounds the observed longitudinal positions to model units
instead of truncating them; velocities stay truncated (rounding would turn small residual speeds
of parked cars into 1 and contradict their `v = 0` invariant).
`UCD_SHIFT_TO_PLAN_*` (each in `[0, 1]`) move the observed longitudinal position, lateral position
(technical lane) and velocity by that fraction towards the state the last plan expects for the
current step (MC step 1 of its trace) before snapping to the MC grid (`convertHEToMC`), which makes
shortcuts succeed more often. No shift is applied when the car is not on the planned section/arc,
on the first cycle or after recycling.
`UCD_STEER_EVERY_FRAME` recomputes the steering at each of the 30 simulation frames of a policy step
instead of holding it: every forward-driving car aims at its next plan point (the one it is to reach at
the end of the step) with the same pure-pursuit law in its own frame, and at a point 0.25 m ahead on the plan
once it has nearly reached that point (`FrameSteering` in [morty_helper.py](morty_helper.py)). The
acceleration and the pure-pursuit formulas of the policy step are unchanged, and the per-frame steering
does not apply them. Offline, this cuts the tracking error on the task-11 turns from about 1 m to 0.2 m
(see [JUNCTION_TURNING_EVALUATION.md](JUNCTION_TURNING_EVALUATION.md#steering-at-every-frame)).
It needs `UCD_HEADING_ADAPTATION: 0`. The input mapping adds the heading adaptation times the lateral velocity
to the observed lateral position, which compensates for the lag of the held steering but pushes a car that reaches
its plan point into the neighbouring lane. Task 11 sets both.

Keep `UCD_USE_SHORTCUT: true` and the full 16-entry `UCD_CONFIG_PRIOS` list. The failure
limits stop at the first blind or crashed step; `UCD_MIN_ITERATIONS: 0` retains early
failures instead of silently trying another seed to replace them. Set `UCD_START_SEED`
to the first nonnegative seed to try; subsequent attempts increment it while run IDs
still start at zero. Recorded seeds take precedence during `--dryrun`; older archives
without a seed map use the configured starting seed plus the run ID.

For a single run starting at the template's seed:

```bash
python3 -m morty.morty --live --num_runs 1
```

For task 11, the input mapping considers only the seclets of each car's route
(`NONEGO_ALLOWED_SECTIONS`, see [Compact Junction Location State](#compact-junction-location-state))
and measures the position on a connector along the car's own lane, as the model and the trace
extraction count it. The task overlay keeps every car on its straight route (0 to 1 and 2 to 3);
turning is not enabled (see [JUNCTION_TURNING_EVALUATION.md](JUNCTION_TURNING_EVALUATION.md)). If an observed vehicle
is already above the connector speed limit, the model requires it to slow down
while remaining on that connector; entering above the limit is still forbidden.

Use `--num_runs 100` for a longer campaign. The count must be a nonnegative integer;
zero requests no runs. `UCD_NUM_RUNS` is no longer read from the template.
Missing template keys preserve historical defaults. CLI options for the other
template settings remain rejected. Display, live/experiment mode, replay, and
output-directory management remain CLI controls.

This recommendation preserves bounding-box preference within each candidate list and all
fallbacks. It does not eliminate the known initially blind seeds or establish rare-event
safety. The denser ten-car priority trial also timed out; this recommendation is for the
current five-car setup, not a general guarantee. See the [safety study](morty/MC_SELECTION_EVALUATION.md).

#### Task 7 Measurements (All Configurations)
Measured on Linux with nuXmv 2.2.0, using the former standalone task-7 template unchanged
apart from isolated output/cache paths: ten vehicles, two lanes, sixteen prioritized models,
BMC bound 30, shortcuts enabled, seed 0. Model generation is excluded from cycle times.
The experiment baseline was headless, without video or detailed archives; both modes included
the shared trace-lookup optimization.

| Planning cycle | Experiment mode | Live mode |
|---|---:|---:|
| First full-plan cycle | 99.13 s | 51.32 s |
| Next shortcut cycle | 27.57 s | 4.73 s |
| Following shortcut cycle | 27.07 s | 4.81 s |

All three matched cycles produced identical selected priorities, shortcut decisions, actions,
and vehicle positions, with no crashes or blind steps. Shortcut cycles were about 5.7x faster.
Removing state-dictionary copies reduced coordinate extraction from 4.49 s to about 21 ms on
the first cycle, and from about 250 ms to 7-12 ms on shortcut cycles.

A separate three-repetition measurement of the same task's prepared shortcut query took
4.48-4.55 s for the sixteen-model solver batch, 96-105 ms for result processing, and about
6 ms for coordinate extraction. All prepared models remained byte-identical during that check.

An extended live run completed 22 cycles with no crashes or blind steps before the evaluation's
360-second wall-clock limit. Median completed-cycle time was 4.81 s. Cycles 17 and 18 took
57.59 s and 113.50 s because the existing shortcut policy issued seven and ten planning
attempts. The two moving vehicles passed each other, but had not cleared the full obstacle
corridor. This is not a completed-task or multi-seed safety validation, and **the 100 ms target
is not met**. Solver latency and repeated shortcut attempts remain the dominant limitations;
no model-checking heuristics were changed.

Focused regression checks:

```bash
python3 -m unittest morty.test_live_mode
./bin/runTests --gtest_filter='MortyLiveTests.*:MCTraceTests.*:GeometryScalingTests.*'
```

#### MC Selection Policies
Set `UCD_MC_SELECTION` in the template, then run:

```bash
python3 -m morty.morty --live
```

Add `--force_head` for the optional viewer. Selection options are:

- `all`: the original all-configuration batches and shortcut-first cascade, selecting the
  highest-priority usable result in each batch. This is the default when the key is absent.
- `priority`: one query at a time, with candidate configurations in original priority order.
  It stops at the first usable result and keeps all fallbacks. This is recommended for the
  current five-car scenario.
- `adaptive`: the same one-query orchestration with cost/success-ranked configuration lists.
  It can accept a lower-priority configuration without first trying every stricter one.

Both selective policies are available in either mode. They change which queries run and their order,
not individual solver algorithms, bounds, model parameters, or vehicle dynamics. `priority`
preserves configuration order within each list, not the legacy shortcut-first cascade across
all saved waypoints. Neither policy guarantees the largest feasible box across all targets.

The adaptive selector ranks configurations by observed query cost divided by estimated success
probability, separately for full goals and shortcuts. Estimates reset each run, with original
priority breaking ties. Both selective policies use the following schedule: when shortcuts
look cheaper, first probe at most two configurations
against the nearest saved waypoint. It then tries full-goal configurations, returning on the
first usable result. If those all fail, it tries every remaining eligible configuration/waypoint
pair. Shortcut eligibility retains the previous full-plan winner's priority limit.

No generated package is removed or permanently blacklisted. Every configured full goal and
every eligible saved waypoint remains available before declaring an iteration blind; there is
no total query-count cutoff. Input geometry is prepared from the previous selected trace before
clearing working counterexamples. Skipped configurations cannot supply stale winners, and saved
future plans are retained for shortcut stitching. Exhaustive fallback preserves the candidate
set, but cannot guarantee a solution to an unsatisfiable or timed-out query or future states
reached along a different trajectory.

Separate Linux/nuXmv 2.2.0 measurements used a five-vehicle task-7 setup with two lanes, sixteen
size configurations and BMC bound 30. Both policies were run serially. With shortcuts disabled,
seed 0 completed in 19 planning cycles under both policies, with exactly identical actions and
vehicle positions and zero blind/crashed steps:

| Policy | Solver jobs | Summed solver time | Summed cycle time |
|---|---:|---:|---:|
| All configurations | 304 | 286.24 s | 293.40 s |
| Adaptive | 19 | 21.72 s | 24.87 s |

That is 92.4% less sequential solver time. Model generation and cached startup are excluded.
All sixteen EnvModels, solver commands, scaling files and planner sources were byte-identical
between these runs. The selected translated planner was also identical.

Adaptive completion checks across three seeds, each with shortcuts both enabled and disabled:

| Seed | Shortcuts | Planning cycles | Solver jobs | Summed solver time |
|---|---|---:|---:|---:|
| 0 | Off | 19 | 19 | 21.72 s |
| 0 | On | 19 | 20 | 24.11 s |
| 1 | Off | 18 | 18 | 28.18 s |
| 1 | On | 19 | 25 | 32.21 s |
| 2 | Off | 20 | 20 | 20.61 s |
| 2 | On | 20 | 21 | 22.49 s |

All six runs reached both model completion and the Python success condition with zero blind
steps and crashes. Seed 1 with shortcuts exercised a change from priority 0 to priority 1.
The shortcut-enabled all-config seed-0 baseline completed only two cycles within a 300-second
evaluation limit, using 128 jobs and 292.66 s of solver time. That is a partial baseline, not
an identical-trajectory or completed-run comparison.

The original ten-vehicle master, seed 0, reached the model's `FINISHED` state in 32 cycles,
using 51 jobs and 219.02 s of solver time, with zero blind steps and crashes. The driver ended
normally under its existing completion rule, but the Python success condition remained false:
the forward vehicle was about 9.6 cm short of its continuous-position threshold. This is not
an exact continuous-goal completion claim. Its first planning cycle still took 99.60 s, and
**the 100 ms target remains unmet**. These finite checks are not a universal safety guarantee.

#### Compact UCD Encoding
Tasks 7 and 11 enable `#TEMPLATE.UCD_COMPACT_ENCODING` in their task overlays: integer lane
coordinates, linear lane-jump constraints, projected acceleration, and conservative
parked-state specialization, generated directly by the native pipeline. All 16
bounding-box priorities, shortcuts, and solver bounds are retained. Each task
overlay explicitly sets the option: `true` for tasks 7 and 11, `false` for tasks
0-4 and 10. It is absent from the central config; the native parameter template
defaults to `false` when omitted. Set the option to `false` in the selected task
overlay and restart for the original encoding. Classical non-UCD generation remains unchanged.

After the original 234-query encoding study, 36 production/legacy solves agreed on
bounded feasibility and six bidirectional witness replays passed. The sum of six
matched-query median nuXmv times fell from 25.85 s to 3.86 s, about 6.7x. Production
seeds 0, 1, and 2 finished without blind steps or crashes; seed 1 reached only the
model completion condition, not the continuous Python goal. Median cycles were
0.36-0.50 s: this does not meet the 100 ms target or certify rare-event safety.
Build/run instructions, supported settings, measurements, and reproduction commands
are in [morty/SMV_ENCODING_EVALUATION.md](morty/SMV_ENCODING_EVALUATION.md).

#### Compact Junction Location State
Task 11 also enables three opt-in template parameters that stop the model from carrying
structure no vehicle can use. They are set in
[master_templates/task_11.tpl.json](master_templates/task_11.tpl.json) and default to off in the
native parameter template, so every other task generates the same model as before.

- `COMPACT_LOCATION_STATE`: a location flag is declared only for seclets a car can occupy.
  Connections that are certainly absent from the fixed road graph and, per car, sections outside
  `NONEGO_ALLOWED_SECTIONS` become constant 0 (no variable, no transition rules, no constraints).
  Cars without a section in common are never on the same seclet, which removes their collision and
  ordering constraints. Requires `ALLOW_ZEROLENGTH_SECTIONS` to be `false`.
- `NONEGO_ALLOWED_SECTIONS`: optional map from car id to the sections that car can ever occupy,
  in the nesting of `FIXED_SECTION_CONNECTORS`. Task 11 lists cars 0, 2, 4 and 6 on sections 0 and 1 and
  cars 1, 3, 5 and 7 on sections 2 and 3. The goal (every car on an exit), the input mapping and the recycling
  follow these sections. Cars without an entry
  stay unrestricted, so raising `NONEGOS` stays correct, only less pruned. The input mapping places an observed car
  on the nearest seclet of its own sections; a car outside them would have no initial state, so such a query would
  be infeasible (a blind step) rather than unsafe.
- `FINITE_LANE_COORDINATE`: with `UCD_COMPACT_ENCODING`, declares the lane coordinate as `0 .. 2 * (lanes - 1)`
  instead of an unbounded integer with bounds.

On eight cars this is about 5-6x faster per solve at identical first witness depths; see
[LOCATION_STATE_EVALUATION.md](LOCATION_STATE_EVALUATION.md) for measurements, validation,
limitations and the evaluator ([evaluate_location_state.py](evaluate_location_state.py)), and
[JUNCTION_MC_PROFILE_AND_ABLATIONS.md](JUNCTION_MC_PROFILE_AND_ABLATIONS.md) for the profile, the ablations and the
dead ends behind it. To restore the previous
model set `COMPACT_LOCATION_STATE` and `FINITE_LANE_COORDINATE` to `false` in the task overlay and regenerate
(`NONEGO_ALLOWED_SECTIONS` is then ignored). Allowing cars to turn needs the sets and the add-on that forbids
turning revisited, and more: see [JUNCTION_TURNING_EVALUATION.md](JUNCTION_TURNING_EVALUATION.md), which evaluates a
bounding-box collision encoding for the two turns offline (no overlapping vehicle boxes in any witness checked; about
3x to 7x the model-checking time of a straight query at a turn speed of 8 m/s, 4x to 12x at 6 m/s, because slow
turns make the plans deeper) and lists what a live run still lacks. Turning is not enabled. In place: task-11 cars
steer in their own frame, which the straight routes do not notice and turns need; they steer at
every simulation frame (`UCD_STEER_EVERY_FRAME`, see [Run Configuration](#run-configuration));
`UCD_JUNCTION_TURN_MAX_SPEED` (m/s, default 20 like every connector) limits the speed on the turn connectors (task 11
sets 8 m/s); the model's connector lengths follow the simulation's lanes; and the input mapping, the goal and the
recycling follow the route that `NONEGO_ALLOWED_SECTIONS` fixes per car. Missing are the bounding-box zones in the
generated models (until then the task-11 add-on forbids the turns) and a closed-loop evaluation.

#### Safety and Configuration-Pool Evaluation
The subsequent 40-trial study found blind initial states even with all 16 configurations,
blindness after removing a needed fallback, and crashes in reduced pools despite zero
blind iterations. These results do not justify removing the fallback range or treating
priority relaxation as safety-neutral. See
[morty/MC_SELECTION_EVALUATION.md](morty/MC_SELECTION_EVALUATION.md) for paired-policy results,
physical-clearance measurements, limitations, and the reproducible evaluator commands.
