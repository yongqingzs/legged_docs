# LG-A2 local 2D A* guide

Both arms started at `860ea26`. LG-A2 extends the round 1 guide while retaining MC3 hard collision checking, geometric activation at all speeds, and consecutive-solve side hysteresis. A* uses the native-cell obstacle mask on a coarser search grid to preserve narrow gaps and prevents diagonal corner cutting. The search has a fixed expansion budget. On the experiment’s 5 cm costmap, the 10 cm search can expand 384 nodes and retries at 20 cm with up to 2,200 expansions when it exhausts that budget. The retry uses a 1.2-weighted octile heuristic. The 3.5× length limit admits the approximately 17–18 m EpB bypasses on the 5.5 m lookahead. The rejoin scan samples between waypoints to find the first clear point inside the map.

Near-obstacle costs stay soft. Line-of-sight shortcuts limit their extra exposure to near-obstacle cells. Consecutive frames compare compact obstacle centroids inside a fixed map window. Observed lateral motion adds a soft preference for the trailing side of the obstacle. SIMD batches project route and guide samples, with the nearest guide segment providing running arc progress. The guide uses XY geometry across motion models. The closed-loop matrix and bag replay exercise the inherited Omni configuration. [Experiment patch](exp.diff)

## Release build and CTest

| Arm | CTest targets | C++ targets | C++ cases | Critic cases | Adapter integration |
|---|---:|---:|---:|---:|---|
| Base | 20/22 | 14/14 | 144/144 | 53/53 | Pass, 38 cases |
| LG-A2 | 20/22 | 14/14 | 147/147 | 56/56 | Pass, 38 cases |

Base failed cpplint, uncrustify.
LG-A2 failed cpplint, uncrustify.

CTest used build-local adapter integration copies that inherit DDS 350 for Base and DDS 351 for LG-A2. The Base adapter failed the cached-prefix fallback assertion on its initial run and passed all cases on rerun. [Initial Base result](logs/base-ctest-initial.log)

The LG-A2 straight braking fixture coasts with fixed longitudinal, lateral, and angular velocity limits so its assertions exercise the adapter limiter. The curved braking fixture still exercises the curved rollout.

[Base build](logs/base-build.log) · [LG-A2 full build](logs/exp-build-all-targets.log) · [LG-A2 final rebuild](logs/exp-build.log) · [Base CTest](logs/base-ctest.log) · [LG-A2 CTest](logs/exp-ctest.log)

## CPU 8 paired cold-start latency

Release builds ran 900 trajectories × 50 steps × 2 iterations. Each fixture had four warm-up calls followed by 25 measured calls in each of two batches. Arm order reversed between batches. Each pair used the same frozen input and seed. The optimizer reset its controls and noise before each call. The critic kept its normal consecutive-solve side bias on frozen repeated frames. Wall time covers only `evalControl`.
[Paired samples](offline/solve_timings.csv)

| Arm | Solves | Successful | p50 ms | p95 ms |
|---|---:|---:|---:|---:|
| Base | 600 | 600 | 8.152 | 9.050 |
| LG-A2 | 600 | 600 | 7.153 | 7.762 |

**Offline latency gate PASS**. LG-A2 minus Base was -0.999 ms at p50 and -1.288 ms at p95.
Standalone A* plus polyline simplification took 0.0065 / 0.2193 / 0.2312 ms at p50 / p95 / max over 500 calls.
Full blocked-frame guide evaluation took 0.0672 / 0.3728 / 0.4040 ms at p50 / p95 / max over 600 calls.
Clear-frame route scan on empty controls took 0.0179 / 0.0201 / 0.1061 ms at p50 / p95 / max over 600 calls.
**A* maximum timing target PASS** against the measured 0.500 ms limit.
The full guide timing covers blockage scanning, compact obstacle observation, grid construction, rejoin selection, search, simplification, and side selection. Timing excludes ROS and runs on CPU 8. [Guide timings](offline/guide-timings.csv)

On two synthetic full-width walls, 50/100 calls reached the expansion cap. The remaining calls exhausted the reachable search area. A* took 0.2430 / 0.2569 / 0.2693 ms and full guide evaluation took 0.3329 / 0.3538 / 0.3582 ms at p50 / p95 / max. These maxima are measurements on the listed fixtures. [Budget stress timings](offline/stress-timings.csv)

## Bag 1920 snapshots

The replay rebuilt each terrain grid from the NPZ point cloud and required byte-for-byte agreement with the independent reconstruction. Guide side is the sign of the largest lateral offset from the original route before rejoin. Clearance is the minimum distance from the guide to the occupied cell squares minus the 0.285 m inscribed radius. The guide has XY geometry. MC3 still evaluates the robot footprint and yaw on the MPPI rollouts. The rejoin horizon is measured along the original route. A frozen frame can have a map-wide bypass outside the local guide search budget. EpB’s paths start by heading around the back of the pocket. The snapshot replay measures a single optimized control sequence per seed.

Each velocity triple is the first control of the selected optimized sequence in m/s, m/s, rad/s using the same seed (3517) in both arms. The paired CSV also records the command returned by `evalControl`, which can use the next control when sequence shifting is enabled.

| Time s | Phase | LG-A2 guide | Side | Min. disc clearance m | Guide length m | Base initial (vx, vy, wz) | LG-A2 initial (vx, vy, wz) |
|---:|---|---|---|---:|---:|---|---|
| 40 | Approach | Clear guide | left | 0.085 | 1.81 | `(+0.076, -0.027, +0.056)` | `(+0.012, +0.001, +0.032)` |
| 44 | Approach | Clear guide | left | 0.075 | 1.66 | `(+0.062, -0.130, +0.160)` | `(-0.028, -0.083, +0.177)` |
| 52 | Stalled | Clear guide | left | 0.079 | 1.63 | `(+0.043, +0.008, -0.020)` | `(-0.067, +0.049, -0.010)` |
| 60 | Stalled | Clear guide | left | 0.079 | 1.62 | `(+0.021, -0.003, -0.007)` | `(-0.029, -0.008, +0.057)` |
| 68 | Stalled | Clear guide | left | 0.069 | 1.68 | `(-0.012, +0.011, +0.089)` | `(-0.037, +0.013, +0.007)` |
| 108 | Approach | Clear guide | right | 0.073 | 17.42 | `(+0.177, +0.031, +0.027)` | `(+0.118, +0.083, -0.021)` |
| 114 | Stalled | Clear guide | right | 0.242 | 17.64 | `(+0.050, -0.032, -0.013)` | `(-0.013, +0.050, +0.005)` |
| 120 | Stalled | Clear guide | right | 0.143 | 17.79 | `(+0.001, +0.003, -0.033)` | `(-0.033, +0.029, +0.039)` |
| 126 | Stalled | Clear guide | right | 0.142 | 18.26 | `(-0.017, -0.046, +0.012)` | `(+0.031, +0.011, -0.014)` |

Clear guides on 5/5 for EpA and 4/4 for EpB. Round 1 found 5/5 for EpA and 0/4 for EpB.

[Fixture metadata](offline/frames.csv) · [Guide polylines](offline/guide-paths.csv) · [Paired velocities](offline/solve_timings.csv)

## Closed-loop cmd_vel matrix

The 57 pairs used the five inherited groups. CPUs 8–9 used DDS 350 and CPUs 10–11 used DDS 351. Each pair ran on the same lane with alternating arm order. Both arms used the same configuration and 0.15 m/s and 0.15 rad/s effective speed thresholds. Stuck means every position in a 4 s window stayed within 0.10 m of its first position. Latency pools all measured `evalControl` calls within each arm and group. [Per-run metrics](metrics.csv) · [Matrix log](logs/matrix.log)

| Group | Arm | Pass | Collision | Stuck | Timeout | Error | Solves | p50 ms | p95 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| hard-near | Base | 10 | 0 | 0 | 0 | 0 | 568 | 9.071 | 13.402 |
| hard-near | LG-A2 | 10 | 0 | 0 | 0 | 0 | 754 | 6.993 | 9.785 |
| hard-original | Base | 13 | 3 | 1 | 0 | 0 | 1362 | 7.401 | 14.048 |
| hard-original | LG-A2 | 15 | 1 | 1 | 0 | 0 | 1616 | 7.924 | 12.980 |
| hard-speed-paired | Base | 12 | 0 | 0 | 0 | 0 | 1125 | 9.199 | 13.555 |
| hard-speed-paired | LG-A2 | 12 | 0 | 0 | 0 | 0 | 1276 | 8.857 | 12.680 |
| measured-near | Base | 6 | 0 | 0 | 0 | 0 | 352 | 7.767 | 11.636 |
| measured-near | LG-A2 | 6 | 0 | 0 | 0 | 0 | 499 | 8.553 | 13.848 |
| measured-speed | Base | 11 | 0 | 1 | 0 | 0 | 1159 | 9.110 | 13.871 |
| measured-speed | LG-A2 | 12 | 0 | 0 | 0 | 0 | 1314 | 9.039 | 12.502 |
| Total | Base | 52 | 3 | 2 | 0 | 0 | 4566 | 8.577 | 13.711 |
| Total | LG-A2 | 55 | 1 | 1 | 0 | 0 | 5459 | 8.077 | 12.702 |

**Closed-loop latency gate PASS**. LG-A2 minus Base was -0.500 ms at p50 and -1.009 ms at p95.

LG-A2 passed 16/16 near starts and 24/24 speed scenarios.

### Pairs with different outcomes

| Group | Scenario | Round | Base | LG-A2 |
|---|---|---:|---|---|
| hard-original | `moving_person_crossing` | 1 | Collision | Pass |
| hard-original | `u_turn_corridor` | 1 | Collision | Pass |
| measured-speed | `center_box` | 3 | Stuck | Pass |

`moving_person_crossing` recorded Base collision at 0.000 m minimum clearance and LG-A2 pass at 0.083 m minimum clearance.
Four additional crossing pairs ran with the same configuration. Base passed 1/4 and LG-A2 passed 3/4. [Crossing repeats](logs/crossing-pilot.log)

### Early avoidance on passing runs

An approach sample has an obstacle intersecting the nominal route-following footprint within the next 2.5 m of route arc. Nominal footprints are sampled every 0.10 m; moving obstacles use the sample timestamp. Clearance is measured from the simulated footprint to the blocking obstacles. Lateral deviation is the XY distance to the original route. The table averages per-run metrics over pairs where both arms passed and both had approach samples. Early lateral deviation covers the 1.5–2.5 m portion of the approach. Worst clearance is the smallest per-run minimum in the group. [All passing runs and whole-run deviation](metrics.csv)

| Group | Pairs | Arm | Mean of minimum approach clearance m | Mean approach lateral m | Mean of max approach lateral m | Mean lateral at 1.5–2.5 m | Worst clearance m |
|---|---:|---|---:|---:|---:|---:|---:|
| hard-near | 10 | Base | 0.096 | 0.319 | 0.592 | — | 0.087 |
| hard-near | 10 | LG-A2 | 0.106 | 0.314 | 0.614 | — | 0.090 |
| hard-original | 7 | Base | 0.201 | 0.425 | 0.962 | 0.097 | 0.057 |
| hard-original | 7 | LG-A2 | 0.182 | 0.390 | 0.696 | 0.070 | 0.070 |
| hard-speed-paired | 12 | Base | 0.173 | 0.502 | 1.022 | 0.148 | 0.081 |
| hard-speed-paired | 12 | LG-A2 | 0.212 | 0.508 | 0.875 | 0.096 | 0.162 |
| measured-near | 6 | Base | 0.117 | 0.342 | 0.646 | — | 0.101 |
| measured-near | 6 | LG-A2 | 0.114 | 0.332 | 0.651 | — | 0.086 |
| measured-speed | 11 | Base | 0.191 | 0.473 | 0.999 | 0.131 | 0.085 |
| measured-speed | 11 | LG-A2 | 0.229 | 0.506 | 0.884 | 0.101 | 0.185 |
| Total | 46 | Base | 0.158 | 0.423 | 0.865 | 0.130 | 0.057 |
| Total | 46 | LG-A2 | 0.176 | 0.424 | 0.764 | 0.092 | 0.070 |

For hard-original, the mean of per-run minimum clearances was 0.182 m for LG-A2 and 0.201 m for Base. The round 1 LG-A value was 0.139 m on its passing-pair cohort. [Round 1 summary](../local_guide_a/summary.md)

In the straight, centered-box scenario, the first 0.10 m of lateral deviation occurred at a mean distance of 2.28 m from the box’s front face for LG-A2 and 1.45 m for Base across 6 passing pairs with a measured steering onset.

## Reproduction

Pin the driver commands with `taskset -c 8-11`. Run `./build_release.sh base exp`, then `./run_release_checks.sh base` and `./run_release_checks.sh exp`. Run `./offline/run.sh benchmark` followed by `./offline/run.sh guide` with the simulation stopped. After the guide benchmark, run `./offline/run.sh stress` for the search budget fixtures. Run `./sim/run.sh --cpu-lanes 8,9 10,11 --domain-offset 350` for the closed-loop matrix. The simulator resumes completed cases from local `runs/`.
