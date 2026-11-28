# Factored Perpendicular-Crossing Encoding

Date: 2026-11-28. Linux, bundled nuXmv, existing Release native library.

## Status

The omitted-lane-combination blocker was resolved on 2026-11-28. Eligibility was
previously decided at predicate emission and read again during aggregate expansion;
the second lookup could include references to predicates that had not been emitted.
The original geometry decision now emits either real predicates or literal `FALSE`
predicates. The aggregate references all lane combinations without another eligibility
lookup. This preserves excluded cases as false and guarantees references exist.

The option still defaults to `false`. The repair does not modify active or master
configurations. Earlier all-lane benchmark encodings were checked against the repaired
generator and match apart from whitespace, so the recorded results remain applicable.
Closed-loop adoption checks remain necessary as described below.

## Implementation

`FACTORED_CROSSING_CHECKS` is an opt-in template parameter, defaulting to `false`.
It selects a factored collision relation for fixed straight route pairs that meet
the existing perpendicular test (`sin(angle difference)^2 > 0.999`). Oblique
crossings retain the original encoding. No task number or permanent vehicle-route
assignment is required.

For each lane combination, the generator shares the two individual
vehicle crossing-zone predicates across ordered vehicle pairs. Each pair then
has one collision predicate combining the lane alternatives. Excluded combinations
have literal `FALSE` predicates. All ordered
pairs, including self-pairs, remain. The existing lane-combination eligibility,
scaled station constants, strict inequalities and `cnt = 0` exemption are unchanged.

For the recorded eight-car, three-lane model, crossing definitions fall from
1,600 to 464 (400 shared predicates plus 64 pair predicates). The crossing block
falls from 704,376 to 223,071 bytes, about 68% smaller. This is not the more
aggressive route-pruning or arithmetic lookup optimization discussed previously.

The implementation does not enable turns, change bounds or priorities, or add
between-step collision protection. It preserves the existing safety limitations.
No active or master configuration was modified.

## Validation

- Three native regressions pass for the original vehicle-box extents, the opt-in
  branch and excluded lane cases, including retention of all pairs and the legacy switch.
- The evaluator reconstructs every conjunction in the factored Boolean DAG and
  compares it with the original conjunctions, grouped by ordered pair. It also
  checks that every collision definition has the original invariant guard.
- Passing native-generated fixtures cover two/eight/three cars, two/three lanes,
  varied scaling, omitted lane combinations and the unchanged oblique fallback.
- An independent nuXmv combinational miter checks each ordered pair in the filtered
  fixture over arbitrary integer stations, independent route flags and all legal
  lane positions. It finds no collision-relation difference. This is a local
  collision-encoding check, not a whole-driving-model equivalence proof.
- All timed solves agree on bounded feasibility and first witness depth.
- Both successful persistent-query fixtures pass bidirectional projected witness
  replay in fresh nuXmv processes, covering positions, velocities, lanes and
  section/connector identity. Replay timing is excluded from the benchmark.

## Matched-Query Results

Three repetitions per encoding, sequential solves with alternating order, original
bound 50, identical observations/goals and unchanged model outside the crossing
block. Persistent timings include the production pool's per-query preprocessing
cache checks and startup on the first repetition. These are offline fixed-query
measurements, not changing-observation sequences or complete driving cycles.

| Query | Backend | Result | Legacy Median | Factored Median | Speedup |
|---|---|---|---:|---:|---:|
| Current saved query | Fresh process | SAT, depth 8 | 7.24 s | 6.45 s | 1.12x |
| Current saved query | Persistent | SAT, depth 8 | 12.67 s | 7.01 s | 1.81x |
| Archived seed 0, initial | Persistent | SAT, depth 13 | 86.68 s | 62.74 s | 1.38x |
| Archived seed 3, initial | Persistent | No witness through 50 | 8.22 s | 6.30 s | 1.30x |

The three persistent medians sum to 107.57 s versus 76.05 s, about 29% less query
time. The sample is small and timings are load-sensitive. Persistent and fresh
process timings are not interchangeable: parameterizing observations can change
solver behavior, not just startup cost.

Original model SHA-256:
`b33643b669ce39c38627462489a726d6d937e5e027f9febff8b0b42bad41d753`.
Main-model hashes and per-repetition timings are saved in evaluator summaries.
The recorded sources are the November 27 archives in
`examples/exp/detailed_archive/run_0.zip.zip` and `run_3.zip.zip`, using the
`1_initialized/_config_vehlen=9_vehwidth=9` snapshots and the planner translation
from iteration 0. The current-query snapshot was copied before running solves.

Temporary benchmark artifacts from this session:

- `/tmp/vfm-crossing-current-20261128`
- `/tmp/vfm-crossing-persistent-20261128`
- `/tmp/vfm-crossing-seed0-20261128`
- `/tmp/vfm-crossing-seed3-20261128`
- `/tmp/vfm-crossing-fixtures-20261128`

## Reproduction

Run from the repository root with the existing native library and bundled solver:

```bash
python3 -m morty.evaluate_crossing_encodings --self-test
python3 -m morty.evaluate_crossing_encodings \
  --package examples/exp_config_vehlen=9_vehwidth=9 \
  --config morty/envmodel_config.json \
  --output tmp/crossing_comparison --persistent --repeats 3
```

Use a new output directory. Omit `--persistent` for fresh-process comparisons.
The evaluator checks that the configuration regenerates the supplied package's
original crossing block before replacing it; observations, goals and all other
model text remain unchanged. Input packages and the active configuration are not
written. Unsupported layouts, solver errors, mismatched outcomes/depths and
timeouts fail the evaluation rather than counting as successful comparisons.

To try the encoding, add `"FACTORED_CROSSING_CHECKS": true` under
`#TEMPLATE` and regenerate models. Setting it to `false` and regenerating restores
the original encoding. No native rebuild is needed for this template-only change.

## Adoption Gate

The first screening is encouraging, but keep the default off until held-out
changing-observation sequences and closed-loop runs check crash/blind rates and
clearance. Equivalent encodings can choose different witnesses and therefore
different continuous trajectories. A later turn-enabled collision encoding must
cover turns, merges and seclet boundaries before performance comparisons are
meaningful; simply removing the no-turn constraints is not sufficient.