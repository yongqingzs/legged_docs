# LG-C2 · 10 cm continuous geodesic field

Base and LG-C2 are separate Release checkouts of `860ea262953273d33834606a7d7c4cbc573fec36`. Both use the same MC3 hard-collision code and actuator thresholds. LG-C2 uses the same route score at all measured speeds and retains the baseline `scoreGoal()` for the goal approach. [Patch](exp.diff)

The 12 m window has a 120 × 120 field. Native 5 cm occupied squares are expanded by the inscribed radius plus 1.25 cm before testing the field centers. A bucket-queue 8-connected Dijkstra run prevents diagonal corner cutting and adds a one-unit surcharge beside blocked cells to axial and diagonal costs of 10 and 14. The seed is the first clear path sample at or past the lookahead, with a fallback to the latest clear sample before it. A blocked start cell can query the nearest reachable clear center in its one-cell neighborhood within 0.15 m. Other blocked and disconnected queries receive a finite high distance.

The experiment uses 75% bilinear terminal distance and 25% mean distance sampled every eight steps. A separate route-only gain of 2.4 strengthens the gradient while keeping goal-approach gains fixed. The measured configuration sets the optional heading penalty to zero. The initial live pilot found a valid rightward corridor route but stalled under the initial score. After increasing the gain, the four close-start pilots passed across the hard and measured actuators. [Configurations](sim/config) · [Initial pilot](logs/pilot.log) · [Gain pilot](logs/tune-120.log)

When the inflated rectangle between the robot and the seed is clear, the field can defer the queue. Inside the rectangle's clear rim, all four bilinear samples have the same octile costs that Dijkstra would produce. A query outside the certified area or a request for a downhill successor expands the same field on demand. The route critic reuses the field across optimizer iterations. The closed-loop comparison below includes both the unconditional and deferred implementations.

## Release and CTest

Both Release builds succeeded. All C++ targets and adapter integration cases passed. Both full CTest runs reported the same existing `cpplint` and `uncrustify` findings. [Base CTest](logs/ctest-base.log) · [LG-C2 CTest](logs/ctest-exp.log)

| Scope | Base | LG-C2 |
|---|---:|---:|
| Full CTest targets | 20/22 | 20/22 |
| C++ CTest targets | 14/14 | 14/14 |
| C++ cases | 144/144 | 143/143 |
| Critic cases | 53/53 | 52/52 |
| Route-progress cases | 13/13 | 12/12 |
| Adapter integration cases | 38/38 | 38/38 |

The route tests cover open-field descent, detouring around a wall at 0.1 and 0.9 m/s, an offset 0.80 m gap with a 0.57 m padded width, a grazing start, blocked and invalid targets, and agreement between deferred and full expansion. The adapter fixture for the downstream braking limiter now holds the trajectory straight with fixed forward speed, zero lateral speed and zero yaw rate. Base passed the original fixture. LG-C2's initial run failed that fixture with its own obstacle-aware scoring still active. [Initial LG-C2 CTest](logs/ctest-exp-initial.log)

## CPU 0 paired cold-start latency

Both arms ran 600 successful timed `evalControl` calls with 900 trajectories × 50 steps × 2 iterations. The replay used 12 frozen fixtures with four warm-ups per fixture, 25 pairs per fixture in each batch, matched random seeds after resetting the optimizer, and asynchronous noise regeneration disabled. The second batch reversed the arm order. p50 is the median and p95 is nearest rank. [Paired solves](offline/paired_solves.csv)

| Arm | Successful solves | p50 ms | p95 ms |
|---|---:|---:|---:|
| Base | 600/600 | 8.165 | 9.297 |
| LG-C2 | 600/600 | 7.533 | 8.014 |
| LG-C2 − Base | | −0.632 | −1.283 |

The offline latency gate passed. Standalone field construction over 600 builds measured **0.309 / 0.335 / 0.483 ms** p50/p95/max. The standalone timings force native inflation, seed search, and full expansion on every build. [Field samples, batch 1](offline/exp-1-poses.csv.field_ms) · [Batch 2](offline/exp-2-poses.csv.field_ms)

## Bag 1920 frozen snapshots

The reconstructed native terrain layer matched every archived 5 cm cell. Commands are the raw `evalControl` outputs for the first paired seed. Flow is the displacement in the robot frame after following approximately 0.75 m of the descending cell chain. Positive x is forward and positive y is left. Both sweep columns show the result and the sampled minimum padded-footprint clearance over the 2.5 s weighted rollout. The check interpolates between poses against the frozen native occupied squares. [Per-frame metrics](offline/bag_metrics.csv) · [Field traces](offline/exp-1-poses.csv.flow)

| Time s | Flow Δx, Δy m | Side | Base vx, vy, wz | LG-C2 vx, vy, wz | Base sweep, m | LG-C2 sweep, m |
|---:|---|---|---|---|---|---|
| 40 | (-0.021, -0.824) | right | (+0.098, -0.042, +0.062) | (+0.011, +0.038, +0.026) | clear, 0.209 | clear, 0.198 |
| 44 | (-0.444, -0.628) | rear-right | (+0.085, -0.171, +0.231) | (+0.038, -0.098, +0.303) | clear, 0.158 | clear, 0.190 |
| 52 | (-0.510, -0.450) | rear-right | (+0.064, +0.017, -0.015) | (-0.014, +0.099, +0.042) | clear, 0.058 | clear, 0.043 |
| 60 | (-0.566, -0.583) | rear-right | (+0.043, +0.001, -0.001) | (-0.090, -0.010, +0.028) | clear, 0.064 | clear, 0.055 |
| 68 | (-0.510, -0.493) | rear-right | (+0.004, +0.024, +0.136) | (+0.044, +0.003, +0.070) | clear, 0.066 | clear, 0.066 |
| 108 | (-0.732, +0.079) | rear-left | (+0.254, +0.041, +0.067) | (+0.155, +0.032, +0.011) | clear, 0.071 | clear, 0.071 |
| 114 | (-0.790, -0.025) | rear | (+0.060, -0.055, -0.016) | (+0.086, -0.057, +0.060) | clear, 0.179 | clear, 0.179 |
| 120 | (-0.773, +0.012) | rear | (+0.012, +0.006, -0.016) | (-0.006, +0.080, -0.048) | clear, 0.185 | clear, 0.180 |
| 126 | (-0.783, +0.018) | rear | (-0.029, -0.047, +0.045) | (+0.085, +0.043, +0.028) | clear, 0.159 | clear, 0.158 |

The field reached its seed in all nine frames, and both arms cleared all nine padded-footprint sweeps. The initial LG-C2 rollouts still fell short of completing either escape. At 52 s the initial lateral command pointed left while the field pointed rear-right. The EpB field paths from 114 to 126 s were about 14.9–15.2 m long, and the first 2.5 s rollouts moved only a small fraction of that distance.

## Closed-loop cmd_vel matrix

Both arms ran all 57 cases, with each pair assigned to the same lane and arm order alternating within the scenario groups. CPUs 0–1 used DDS domain 330 and CPUs 2–3 used domain 331. The final matrix took 515.9 s. The latency columns pool all measured `evalControl` calls in each group. A run is stuck when every pose in the last 4 s stays within 0.10 m of the first pose in that window. [Per-run metrics](metrics.csv) · [Final run log](logs/matrix.log)

The final closed-loop latency gate **failed**. LG-C2 changed p50 by -0.925 ms and p95 by +0.045 ms. The unconditional build changed p50 by -0.260 ms and p95 by +0.008 ms and **failed** the gate in its own 57-pair run. [Unconditional comparison](unconditional/matrix-table.md) · [Unconditional per-run metrics](unconditional/metrics.csv)

LG-C2 passed **16/16** close starts and **24/24** speed cases. Base passed 16/16 and 23/24, respectively.

| Group | Arm | Pass | Collision | Stuck | Timeout | Error | Solves | p50 ms | p95 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| hard-near | Base | 10 | 0 | 0 | 0 | 0 | 570 | 9.903 | 15.401 |
| hard-near | LG-C2 | 10 | 0 | 0 | 0 | 0 | 726 | 9.092 | 15.788 |
| hard-original | Base | 14 | 2 | 1 | 0 | 0 | 1459 | 9.855 | 13.896 |
| hard-original | LG-C2 | 14 | 2 | 1 | 0 | 0 | 1342 | 8.335 | 14.839 |
| hard-speed-paired | Base | 11 | 0 | 1 | 0 | 0 | 1116 | 9.995 | 13.406 |
| hard-speed-paired | LG-C2 | 12 | 0 | 0 | 0 | 0 | 1044 | 9.626 | 13.291 |
| measured-near | Base | 6 | 0 | 0 | 0 | 0 | 353 | 9.453 | 16.069 |
| measured-near | LG-C2 | 6 | 0 | 0 | 0 | 0 | 443 | 8.836 | 12.347 |
| measured-speed | Base | 12 | 0 | 0 | 0 | 0 | 1187 | 9.137 | 13.328 |
| measured-speed | LG-C2 | 12 | 0 | 0 | 0 | 0 | 1052 | 7.870 | 11.788 |
| Total | Base | 53 | 2 | 2 | 0 | 0 | 4685 | 9.685 | 14.093 |
| Total | LG-C2 | 54 | 2 | 1 | 0 | 0 | 4607 | 8.760 | 14.138 |

### Approach clearance and steering

Approach samples have at most 2.5 m of geometric clearance from the physical footprint to the nearest solid obstacle. Collisions count as zero gap. Mean lateral deviation pools samples and measures distance to the original path. Mean run minimum averages the per-run minimum gaps.

| Group | Arm | Runs with approach | Min gap m | Mean of run-min gaps m | Mean lateral m | Max lateral m |
|---|---|---:|---:|---:|---:|---:|
| hard-near | Base | 10 | 0.090 | 0.105 | 0.312 | 0.723 |
| hard-near | LG-C2 | 10 | 0.054 | 0.099 | 0.261 | 0.591 |
| hard-original | Base | 15 | 0.000 | 0.113 | 0.267 | 2.118 |
| hard-original | LG-C2 | 15 | 0.000 | 0.125 | 0.281 | 1.178 |
| hard-speed-paired | Base | 12 | 0.067 | 0.201 | 0.398 | 1.145 |
| hard-speed-paired | LG-C2 | 12 | 0.060 | 0.161 | 0.383 | 1.116 |
| measured-near | Base | 6 | 0.084 | 0.116 | 0.337 | 0.803 |
| measured-near | LG-C2 | 6 | 0.068 | 0.104 | 0.263 | 0.582 |
| measured-speed | Base | 12 | 0.095 | 0.172 | 0.399 | 1.095 |
| measured-speed | LG-C2 | 12 | 0.064 | 0.197 | 0.381 | 1.098 |
| Total | Base | 55 | 0.000 | 0.144 | 0.344 | 2.118 |
| Total | LG-C2 | 55 | 0.000 | 0.141 | 0.320 | 1.178 |

The `center_box` steering distance is the distance from the robot center to the front face at the first sample with at least 0.10 m of lateral deviation. The recorded means were 1.36 m (6/7 runs) for Base and 2.70 m (7/7 runs) for LG-C2. Across the six pairs with a reading in both arms, the LG-C2 mean was 2.68 m.

| Group | Round | Base steering m | LG-C2 steering m |
|---|---:|---:|---:|
| hard-original | 1 | 1.374 | 2.881 |
| hard-speed-paired | 1 | 1.513 | 2.518 |
| hard-speed-paired | 2 | — | 2.827 |
| hard-speed-paired | 3 | 1.555 | 2.698 |
| measured-speed | 1 | 0.804 | 2.705 |
| measured-speed | 2 | 1.422 | 2.468 |
| measured-speed | 3 | 1.512 | 2.808 |

### Paired outcomes

| Group | Scenario | Round | Base | LG-C2 |
|---|---|---:|---|---|
| hard-speed-paired | center_box | 2 | Stuck | Pass |

- Both arms collided in `fast_head_on_person`.
- Both arms collided in `moving_person_crossing`.
- Both arms got stuck in `stacked_floor_goal`.
