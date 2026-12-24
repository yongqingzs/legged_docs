# LG-A local collision-free guide

Both arms started at `860ea26`. Guide activation uses pose, route, and occupancy geometry. LG-A scans up to 3.0 m of forward route for hard obstacles within the inscribed radius plus 1.25 native cells (6.25 cm in this experiment). Blocked routes use 8-connected A* on a 10 cm grid in the 5 cm experiment costmap. Inflating native obstacle runs directly into the search grid preserves narrow gaps. Impassable search cells cover the footprint inscribed radius and half a search-cell diagonal. A* prevents diagonal corner cutting, charges a small proximity penalty, and bounds the search cost to 1.25 times the local lookahead. A 12% cost surcharge on the opposite side of a nearby blockage biases consecutive guides. Line-of-sight simplification produces a polyline cached per solve. MC3 supplies the hard collision check.

Running progress uses the remaining arc length at each rollout sample’s nearest guide projection, plus distance-to-polyline alignment. Standard route scoring uses the same segment projections in SIMD batches for dense paths. The initial fixed-target version inflated already-pooled hard cells, which closed the narrow head-on gap and let the search route around the back of the corridor. In that first matrix Base passed 55/57 and LG-A passed 46/57. The reported matrix uses native-cell inflation, arc progress, and a bounded local search. [Experiment patch](exp.diff) · [Initial matrix](logs/running-target-matrix.log)

## Release build and CTest

| Arm | CTest targets passed | C++ targets passed | C++ cases passed | Critic cases passed |
|---|---:|---:|---:|---:|
| Base | 20/22 | 14/14 | 144/144 | 53/53 |
| LG-A | 20/22 | 14/14 | 144/144 | 53/53 |

Base failed cpplint, uncrustify.
LG-A failed cpplint, uncrustify.

The inherited adapter integration selected DDS 197 during an initial Base run. That process was stopped. The reported CTest runs use a build-local copy of the adapter test that respects DDS 300 for Base and DDS 301 for LG-A. The LG-A straight braking fixture coasts with fixed longitudinal, lateral, and angular velocity limits so its assertions exercise the adapter limiter. The curved braking fixture still exercises the curved rollout.

[Base build](logs/base-build.log) · [LG-A build](logs/exp-build.log) · [Base CTest](logs/base-ctest.log) · [LG-A CTest](logs/exp-ctest.log)

## CPU 0 paired cold-start latency

Release builds ran 900 trajectories × 50 steps × 2 iterations. Each fixture had four warm-up calls followed by 25 measured calls in each of two batches. Arm order reversed between batches. Each pair used the same frozen input and seed. The optimizer reset its controls and noise before each call. The critic kept its normal consecutive-solve side bias on frozen repeated frames. Wall time covers only `evalControl`.
[Paired samples](offline/solve_timings.csv)

| Arm | Solves | Successful | p50 ms | p95 ms |
|---|---:|---:|---:|---:|
| Base | 600 | 600 | 8.238 | 9.166 |
| LG-A | 600 | 600 | 7.270 | 7.854 |

**Offline latency gate PASS**. LG-A minus Base was -0.968 ms at p50 and -1.311 ms at p95.
Standalone A* plus polyline simplification took 0.0053 / 0.0334 / 0.0391 ms at p50 / p95 / max over 500 calls.
Full blocked-frame guide evaluation took 0.0780 / 0.1242 / 0.1418 ms at p50 / p95 / max over 600 calls.
Clear-frame route scan on empty controls took 0.0182 / 0.0199 / 0.0312 ms at p50 / p95 / max over 600 calls.
Timing excludes ROS and runs on CPU 0. [Guide timings](offline/guide-timings.csv)

## Bag 1920 snapshots

The replay rebuilt each terrain grid from the NPZ point cloud and required byte-for-byte agreement with the independent reconstruction. Guide side is the sign of the largest lateral offset from the original route before rejoin. Clearance is the minimum distance from the guide to the occupied cell squares minus the 0.285 m inscribed radius. The guide has XY geometry. MC3 still evaluates the robot footprint and yaw on the MPPI rollouts. The rejoin horizon is measured along the original route. A frozen frame can have a map-wide bypass outside the local guide search budget.

Each velocity triple is the first control of the selected optimized sequence in m/s, m/s, rad/s using the same seed (3517) in both arms. The paired CSV also records the command returned by `evalControl`, which can use the next control when sequence shifting is enabled.

| Time s | Phase | LG-A guide | Side | Min. disc clearance m | Guide length m | Base initial (vx, vy, wz) | LG-A initial (vx, vy, wz) |
|---:|---|---|---|---:|---:|---|---|
| 40 | Approach | Clear guide | left | 0.085 | 1.77 | `(+0.076, -0.027, +0.056)` | `(+0.017, -0.007, +0.027)` |
| 44 | Approach | Clear guide | left | 0.080 | 1.54 | `(+0.062, -0.130, +0.160)` | `(-0.029, -0.138, +0.218)` |
| 52 | Stalled | Clear guide | left | 0.081 | 1.57 | `(+0.043, +0.008, -0.020)` | `(-0.067, +0.044, -0.006)` |
| 60 | Stalled | Clear guide | left | 0.081 | 1.56 | `(+0.021, -0.003, -0.007)` | `(-0.064, -0.046, +0.090)` |
| 68 | Stalled | Clear guide | left | 0.069 | 1.60 | `(-0.012, +0.011, +0.089)` | `(-0.022, +0.025, -0.009)` |
| 108 | Approach | No local path | — | — | — | `(+0.177, +0.031, +0.027)` | `(+0.177, +0.031, +0.027)` |
| 114 | Stalled | No local path | — | — | — | `(+0.050, -0.032, -0.013)` | `(+0.050, -0.032, -0.013)` |
| 120 | Stalled | No local path | — | — | — | `(+0.001, +0.003, -0.033)` | `(+0.001, +0.003, -0.033)` |
| 126 | Stalled | No local path | — | — | — | `(-0.017, -0.046, +0.012)` | `(-0.017, -0.046, +0.012)` |

[Fixture metadata](offline/frames.csv) · [Guide polylines](offline/guide-paths.csv) · [Paired velocities](offline/solve_timings.csv)

## Closed-loop cmd_vel matrix

The 57 pairs used the five inherited groups. The matrix was measured before a formatting-only final rebuild. CPU 0–1 used DDS 300 and CPU 2–3 used DDS 301. Each pair ran on the same lane with alternating arm order. Both arms used the same configuration and 0.15 m/s and 0.15 rad/s effective speed thresholds. Stuck means every position in a 4 s window stayed within 0.10 m of its first position. Latency pools all measured `evalControl` calls within each arm and group. [Per-run metrics](metrics.csv) · [Matrix log](logs/matrix.log)

| Group | Arm | Pass | Collision | Stuck | Timeout | Error | Solves | p50 ms | p95 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| hard-near | Base | 10 | 0 | 0 | 0 | 0 | 555 | 8.763 | 11.691 |
| hard-near | LG-A | 10 | 0 | 0 | 0 | 0 | 718 | 7.707 | 10.253 |
| hard-original | Base | 15 | 1 | 1 | 0 | 0 | 1545 | 8.519 | 14.570 |
| hard-original | LG-A | 14 | 2 | 1 | 0 | 0 | 1629 | 7.839 | 13.881 |
| hard-speed-paired | Base | 12 | 0 | 0 | 0 | 0 | 1141 | 7.701 | 12.351 |
| hard-speed-paired | LG-A | 12 | 0 | 0 | 0 | 0 | 1289 | 8.424 | 12.540 |
| measured-near | Base | 6 | 0 | 0 | 0 | 0 | 358 | 7.692 | 12.377 |
| measured-near | LG-A | 6 | 0 | 0 | 0 | 0 | 469 | 7.821 | 14.143 |
| measured-speed | Base | 12 | 0 | 0 | 0 | 0 | 1182 | 8.907 | 13.148 |
| measured-speed | LG-A | 12 | 0 | 0 | 0 | 0 | 1312 | 7.392 | 11.592 |
| Total | Base | 55 | 1 | 1 | 0 | 0 | 4781 | 8.446 | 13.422 |
| Total | LG-A | 54 | 2 | 1 | 0 | 0 | 5417 | 7.785 | 12.620 |

**Closed-loop latency gate PASS**. LG-A minus Base was -0.661 ms at p50 and -0.802 ms at p95.

### Pairs with different outcomes

| Group | Scenario | Round | Base | LG-A |
|---|---|---:|---|---|
| hard-original | `moving_person_crossing` | 1 | Pass | Collision |

### Early avoidance on passing runs

An approach sample has an obstacle intersecting the nominal route-following footprint within the next 2.5 m of route arc. Nominal footprints are sampled every 0.10 m; moving obstacles use the sample timestamp. Clearance is measured from the simulated footprint to the blocking obstacles. Lateral deviation is the XY distance to the original route. The table averages per-run metrics over pairs where both arms passed and both had approach samples. The last column covers the 1.5–2.5 m portion of the approach. [All passing runs and whole-run deviation](metrics.csv)

| Group | Pairs | Arm | Mean of minimum approach clearance m | Mean approach lateral m | Mean of max approach lateral m | Mean lateral at 1.5–2.5 m |
|---|---:|---|---:|---:|---:|---:|
| hard-near | 10 | Base | 0.107 | 0.321 | 0.599 | — |
| hard-near | 10 | LG-A | 0.099 | 0.310 | 0.581 | — |
| hard-original | 7 | Base | 0.190 | 0.399 | 0.980 | 0.091 |
| hard-original | 7 | LG-A | 0.139 | 0.356 | 0.646 | 0.061 |
| hard-speed-paired | 12 | Base | 0.167 | 0.476 | 0.977 | 0.137 |
| hard-speed-paired | 12 | LG-A | 0.160 | 0.454 | 0.793 | 0.089 |
| measured-near | 6 | Base | 0.112 | 0.345 | 0.647 | — |
| measured-near | 6 | LG-A | 0.120 | 0.340 | 0.628 | — |
| measured-speed | 12 | Base | 0.177 | 0.477 | 1.010 | 0.128 |
| measured-speed | 12 | LG-A | 0.186 | 0.468 | 0.822 | 0.095 |
| Total | 47 | Base | 0.153 | 0.415 | 0.863 | 0.123 |
| Total | 47 | LG-A | 0.145 | 0.398 | 0.712 | 0.085 |

In the straight, centered-box scenario, the first 0.10 m of lateral deviation occurred at a mean distance of 2.15 m from the box’s front face for LG-A and 1.30 m for Base across 7 passing pairs. Across the wider approach cohort LG-A had lower mean peak deviation and slightly lower minimum clearance.

## Reproduction

Run `./build_release.sh base exp`, then `./run_release_checks.sh base` and `./run_release_checks.sh exp`. Run `./offline/run.sh benchmark` followed by `./offline/run.sh guide` with the simulation stopped. Run `./sim/run.sh --cpu-lanes 0,1 2,3 --domain-offset 300` for the closed-loop matrix. The simulator resumes completed cases from the local `runs/` directory.
