# LG-B experiment

LG-B passed the offline latency gate. Closed-loop p50 and p95 exceeded Base, and LG-B passed 52/57 runs versus 54/57 for Base.

Base and LG-B were built in separate Release checkouts of `860ea26`. LG-B scans 3.0 m of the forward route for geometric blockage and searches an 8-connected 10 cm grid when it finds a blockage with a candidate rejoin point. Search uses the inscribed radius plus 2.5 cm, adds a proximity penalty over a 40 cm band, and weakly favors the previous passing side on consecutive solves. The critic caches the guide for all MPPI iterations in a solve. The guide scores a short lookahead along the detour. Groups of eight route segments use bounding boxes and contiguous coordinates to reduce projection work while retaining the original route geometry. [Source diff](exp.diff)

The outer ramp starts at 1.00 m and reaches its full weight of 0.8 at the effective inner margin. It uses the same minimum footprint-sample distance and the same two-pass chamfer field as the inner term. The outer term samples every second soft-clearance pose and weights each sample by the time it represents. Both arms used the existing 0.42 m configured inner margin and its speed scaling. The C++ fallback inner margin remains 0.45 m. The MC3 hard-collision geometry, thresholds and handling of an initially overlapping footprint follow Base. Offline hard-collision flags matched on all 696 fixed candidate/frame/model combinations. [Candidate scores](offline/base-1-scores.csv) · [LG-B scores](offline/exp-1-scores.csv)

## Release builds and CTest

Both Release builds passed all 15 functional CTest targets and 20 of 22 total targets. The 14 C++ targets passed 144/144 cases, including 53 critic cases, 19 optimizer unit cases, and three `cmd_vel` executive cases. The adapter integration target passed 38/38 cases. The downstream braking integration case uses a zero blockage distance to isolate braking from both MPPI obstacle critics. Both checkouts have inherited repository-wide `cpplint` and `uncrustify` failures. [Base Release build](logs/base-build.log) · [LG-B Release build](logs/exp-build.log) · [Base CTest](logs/base-ctest-final.log) · [LG-B CTest](logs/exp-ctest-final.log)

## CPU 4 paired cold-start latency

Both arms ran 12 fixed costmap snapshots with 900 rollouts, 50 steps, and two MPPI iterations. Each snapshot had four warm-up calls followed by 25 measured calls in each arm order. The optimizer reset before each solve, asynchronous noise regeneration was disabled, and arms were paired by batch, frame, and seed. Only `evalControl` was timed. p50 is the median, and p95 is the nearest-rank percentile. [600 paired timings](offline/solve_timings.csv)

| Arm | Successful solves | p50 (ms) | p95 (ms) |
|---|---:|---:|---:|
| Base | 600/600 | 9.141174 | 9.915740 |
| LG-B | 600/600 | 7.333850 | 7.826946 |

Offline latency gate **passed**. p50 shifted by -1.807324 ms and p95 by -2.088794 ms.

A* search on the blocked snapshots that reached search took 69.8 µs p50 and 196.0 µs p95 over 14 separate diagnostic searches.

## Bag 1920 snapshots

Commands are the first measured cold-start `evalControl` output for the same seed in both arms, in m/s, m/s, and rad/s. Sides are relative to the forward route. A* times show the two separate diagnostic evaluations per frame. [Snapshot CSV](offline/snapshots.csv)

| t (s) | Frame | Base detour | Base (vx, vy, wz) | LG-B guide | LG-B (vx, vy, wz) | A* (µs) |
|---:|---|---|---|---|---|---:|
| 40 | Approach | Inactive | `(0.098, -0.042, 0.062)` | Clear | `(0.098, -0.042, 0.062)` | — |
| 44 | Approach | Inactive | `(0.085, -0.171, 0.231)` | Clear | `(0.085, -0.171, 0.231)` | — |
| 108 | Approach | Inactive | `(0.254, 0.041, 0.067)` | Blocked · no route | `(0.254, 0.041, 0.067)` | 75.599/71.270 |
| 52 | Stalled | Inactive | `(0.064, 0.017, -0.015)` | Clear | `(0.064, 0.017, -0.015)` | — |
| 60 | Stalled | Inactive | `(0.043, 0.001, -0.001)` | Clear | `(0.042, 0.001, -0.000)` | — |
| 68 | Stalled | Inactive | `(0.004, 0.024, 0.136)` | Active · left | `(-0.065, -0.043, 0.011)` | 71.993/70.066 |
| 114 | Stalled | Inactive | `(0.060, -0.055, -0.016)` | Blocked · no route | `(0.060, -0.055, -0.016)` | 68.017/69.680 |
| 120 | Stalled | Inactive | `(0.012, 0.006, -0.016)` | Blocked · no route | `(0.012, 0.006, -0.016)` | 65.745/69.976 |
| 126 | Stalled | Inactive | `(-0.029, -0.047, 0.045)` | Active · right | `(0.092, -0.024, -0.104)` | 26.806/28.399 |

LG-B found a guide on two of six stalled snapshots. The three approach commands matched Base at the displayed precision.

## Closed-loop cmd_vel matrix

The 57 pairs use the five inherited scenario groups. Each pair ran in the same lane, with alternating arm order. CPUs 4–5 used DDS 310 and CPUs 6–7 used DDS 311. Both arms used 0.15 m/s and 0.15 rad/s effective command thresholds and a −0.25 m/s reverse limit. A run was stuck when every position over a 4 s window was within 0.10 m of the window start. Percentiles pool all timed `evalControl` calls within each row. [Per-run metrics](metrics.csv) · [DDS 310 log](logs/matrix-310.log) · [DDS 311 log](logs/matrix-311.log)

| Group | Arm | Pass | Collision | Stuck | Timeout | Error | Solves | p50 ms | p95 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| hard-near | Base | 10 | 0 | 0 | 0 | 0 | 556 | 7.040087 | 10.922837 |
| hard-near | LG-B | 10 | 0 | 0 | 0 | 0 | 842 | 6.751974 | 10.369828 |
| hard-original | Base | 14 | 2 | 1 | 0 | 0 | 1456 | 7.888298 | 12.620205 |
| hard-original | LG-B | 14 | 2 | 1 | 0 | 0 | 1821 | 7.511421 | 13.737771 |
| hard-speed-paired | Base | 12 | 0 | 0 | 0 | 0 | 1123 | 7.684404 | 11.566274 |
| hard-speed-paired | LG-B | 12 | 0 | 0 | 0 | 0 | 1657 | 8.363671 | 13.246434 |
| measured-near | Base | 6 | 0 | 0 | 0 | 0 | 351 | 8.671915 | 13.743419 |
| measured-near | LG-B | 6 | 0 | 0 | 0 | 0 | 523 | 7.518054 | 10.105513 |
| measured-speed | Base | 12 | 0 | 0 | 0 | 0 | 1145 | 7.686798 | 12.050947 |
| measured-speed | LG-B | 10 | 2 | 0 | 0 | 0 | 1542 | 8.937424 | 12.432564 |
| Total | Base | 54 | 2 | 1 | 0 | 0 | 4631 | 7.729012 | 12.245561 |
| Total | LG-B | 52 | 4 | 1 | 0 | 0 | 6385 | 7.870719 | 12.756936 |

Closed-loop latency exceeded the Base limits. p50 shifted by +0.141707 ms and p95 by +0.511375 ms.

### Pairs with different outcomes

| Group | Scenario | Round | Base | LG-B |
|---|---|---:|---|---|
| hard-original | `slalom_two_obstacles` | 1 | Pass | Collision |
| hard-original | `u_turn_corridor` | 1 | Collision | Pass |
| measured-speed | `s_curve_chicane` | 1 | Pass | Collision |
| measured-speed | `slalom_two_obstacles` | 1 | Pass | Collision |

### Clearance and lateral deviation on approach

An approach starts when ground-truth footprint clearance enters the 1.05 m band and ends at its minimum within that episode. This repeats if the robot leaves and re-enters the band. A run beginning inside the band is included from its first sample. Lateral deviation measures planar distance to the original path. The table pools lateral samples, while the median clearance uses each run's minimum. The median minimum clearance across the measured runs fell from 0.107 m to 0.078 m. Full-run metrics are included in the per-run CSV.

| Group | Arm | Approaches | Min clearance (m) | Median of run minima (m) | Mean lateral (m) | Max lateral (m) |
|---|---|---:|---:|---:|---:|---:|
| hard-near | Base | 10/10 | 0.087 | 0.100 | 0.177 | 0.504 |
| hard-near | LG-B | 10/10 | 0.061 | 0.085 | 0.229 | 0.604 |
| hard-original | Base | 15/17 | 0.000 | 0.098 | 0.243 | 2.182 |
| hard-original | LG-B | 15/17 | 0.000 | 0.059 | 0.221 | 1.064 |
| hard-speed-paired | Base | 12/12 | 0.065 | 0.105 | 0.430 | 1.066 |
| hard-speed-paired | LG-B | 12/12 | 0.025 | 0.044 | 0.426 | 1.069 |
| measured-near | Base | 6/6 | 0.103 | 0.137 | 0.163 | 0.516 |
| measured-near | LG-B | 6/6 | 0.071 | 0.093 | 0.206 | 0.607 |
| measured-speed | Base | 12/12 | 0.088 | 0.150 | 0.401 | 1.063 |
| measured-speed | LG-B | 12/12 | 0.000 | 0.067 | 0.438 | 1.078 |
| Total | Base | 55/57 | 0.000 | 0.107 | 0.311 | 2.182 |
| Total | LG-B | 55/57 | 0.000 | 0.078 | 0.330 | 1.078 |

Full-run lateral mean/max in metres, pooled by simulation sample.

- Base 0.312 / 2.182
- LG-B 0.226 / 1.078

The revised guide passed 16/16 near-obstacle runs, versus 16/16 for Base and 2/16 for the initial LG-B build. The initial build used a narrower proximity band and sampled the outer ramp at every soft-clearance pose. The initial report measured lateral deviation during only the first approach episode. [Initial outcomes and timing](initial-matrix/initial-matrix-results.md)
