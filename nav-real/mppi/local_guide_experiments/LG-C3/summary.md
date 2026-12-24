# LG-C3 · Blockage-triggered geodesic route scoring

Base and LG-C3 are isolated Release checkouts at `860ea262953273d33834606a7d7c4cbc573fec36`. Both arms use the same controller configuration, including the 900 × 50 × 2 sampling budget and −0.25 m/s reverse limit. The MC3 hard-collision code is byte-identical. [Planner patch](exp.diff)

Each solve samples the pruned forward route at up to half a native cell of arc spacing, starting at the robot’s projection onto the first segment. The scan checks the padded inscribed disc against native hard cells. A clear route runs the existing polyline cost, with SIMD lanes evaluating separate trajectory samples. A blockage triggers one 10 cm field construction, shared across the optimizer iterations. The 12 m window contains 120 × 120 field cells. Inflation measures from each field center to native 5 cm obstacle rectangles. An eight-neighbor bucket queue computes distances from a clear forward path seed, with blocked diagonal corners excluded.

LG-C3 combines 75% terminal and 25% mean sampled distance by default. It interpolates between reachable field centers and uses a finite high cost outside the reachable field. The robot’s unit flow uses the displacement over up to four descending edges. The reverse penalty multiplier is `clamp(1 + alignment, 0, 1)`, where alignment is the dot product with the forward axis. An unavailable field falls back to the polyline or the existing near-goal objective according to goal proximity. The scan and multiplier depend on geometry.

## Release build and CTest

Both Release builds compiled and installed all targets. The adapter fixture ran from a build-directory copy that inherited DDS domain 341. The full suite recorded the same eight `cpplint` findings and the same seven `uncrustify` file findings in both arms. [Base Release build](logs/base-build.log) · [LG-C3 Release build](logs/exp-build.log) · [Base CTest](logs/ctest-base.log) · [LG-C3 CTest](logs/ctest-exp.log)

| Scope | Base passed | LG-C3 passed |
|---|---:|---:|
| C++ CTest targets | 14/14 | 14/14 |
| C++ test cases | 144/144 | 142/142 |
| Critic test cases | 53/53 | 51/51 |
| Route progress test cases | 13/13 | 11/11 |
| Adapter integration cases | 38/38 | 37/38 |
| Full CTest targets | 20/22 | 19/22 |

LG-C3’s braking-corridor integration test failed at 0.45 m/s, where the fixture expects an exact 0.35 m output path. The fixture disables terrain scoring to exercise the downstream limiter. The route scan still sees the hard cells and can change the optimizer’s path. The focused rerun reproduced the failure at the same assertion, and Base passed. [Base rerun](logs/braking-recheck-base.log) · [LG-C3 rerun](logs/braking-recheck-exp.log)

## Offline paired cold starts

CPU 4 and DDS domain 340 ran 12 frozen bag fixtures with 25 timed seeds per fixture in each of two batches. Optimizer state was reset before each solve and both arms used matching seeds with asynchronous noise regeneration disabled. The second batch reversed the arm order. The terrain layer reproduced all 691,200 native cells in the archive. The timed quantity was `evalControl`. p50 is the median and p95 uses nearest rank. [Paired samples](offline/paired_solves.csv) · [Timing output](logs/offline-timings.log)

| Arm | Successful solves | p50 ms | p95 ms |
|---|---:|---:|---:|
| Base | 600/600 | 9.076 | 10.641 |
| LG-C3 | 600/600 | 8.120 | 8.974 |
| LG-C3 − Base | | −0.956 | −1.667 |

**Offline latency gate passed.** Standalone field construction, including native inflation, seed selection and the bucket search, took **0.192 / 0.219 / 0.252 ms** at p50/p95/max over 600 attempts. This probe requested builds on all 12 fixtures and found a connected start in 11. The production critic activated the field in 7 of the 12 fixtures. [Build samples, batch 1](offline/exp-1-poses.csv.field_ms) · [Batch 2](offline/exp-2-poses.csv.field_ms) · [Activation trace](offline/exp-1-poses.csv.flow_stats)

## Closed-loop cmd_vel

The inherited matrix completed 114 runs in 582.2 s. Each pair ran on the same lane, with arm order alternating across cases. CPUs 4–5 used DDS domain 340, and CPUs 6–7 used domain 341. A run is stuck when every pose in the last 4 s stays within 0.10 m of the first position in that window. Latency statistics pool timed `evalControl` calls across each cohort. [Per-run metrics](metrics.csv) · [Matrix log](logs/matrix.log) · [Lane assignment and runs](runs)

**Closed-loop latency gate failed.** LG-C3 added 0.498 ms at p50 and 0.232 ms at p95. Both arms passed 24/24 speed cases. LG-C3 passed 3/16 close starts, up from round one’s 0/16 and below this round’s Base at 16/16. Both arms collided in `fast_head_on_person` and stalled at the stacked-floor goal.

| Group | Arm | Pass | Collision | Stuck | Timeout | Error | Solves | p50 ms | p95 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| hard-near | Base | 10 | 0 | 0 | 0 | 0 | 563 | 8.266 | 14.743 |
| hard-near | LG-C3 | 1 | 0 | 9 | 0 | 0 | 448 | 8.234 | 14.171 |
| hard-original | Base | 14 | 2 | 1 | 0 | 0 | 1432 | 7.274 | 10.484 |
| hard-original | LG-C3 | 14 | 2 | 1 | 0 | 0 | 1754 | 7.368 | 11.614 |
| hard-speed-paired | Base | 12 | 0 | 0 | 0 | 0 | 1181 | 6.626 | 11.313 |
| hard-speed-paired | LG-C3 | 12 | 0 | 0 | 0 | 0 | 1695 | 7.407 | 12.075 |
| measured-near | Base | 6 | 0 | 0 | 0 | 0 | 354 | 7.084 | 11.691 |
| measured-near | LG-C3 | 2 | 0 | 4 | 0 | 0 | 412 | 7.992 | 12.825 |
| measured-speed | Base | 12 | 0 | 0 | 0 | 0 | 1169 | 6.855 | 12.230 |
| measured-speed | LG-C3 | 12 | 0 | 0 | 0 | 0 | 1696 | 7.725 | 12.219 |
| Total | Base | 54 | 2 | 1 | 0 | 0 | 4699 | 7.089 | 12.023 |
| Total | LG-C3 | 41 | 2 | 14 | 0 | 0 | 6005 | 7.587 | 12.255 |

### Early avoidance

An approach sample is a simulated pose within 2.5 m of the nearest solid obstacle. Clearance is measured from the oriented footprint to obstacle geometry. Contact is recorded as zero. Mean lateral deviation pools those samples, and lateral deviation is distance to the original path polyline. Mean run-min clearance rose 50% in the hard speed cohort and 58% in the measured speed cohort. The close-start clearance figures include runs that stalled short of the obstacle.

| Group | Arm | Runs with approach | Min gap m | Mean of run-min gaps m | Mean lateral m | Max lateral m |
|---|---|---:|---:|---:|---:|---:|
| hard-near | Base | 10 | 0.093 | 0.107 | 0.312 | 0.737 |
| hard-near | LG-C3 | 10 | 0.156 | 0.298 | 0.084 | 0.722 |
| hard-original | Base | 15 | 0.000 | 0.122 | 0.297 | 2.165 |
| hard-original | LG-C3 | 15 | 0.000 | 0.194 | 0.408 | 2.296 |
| hard-speed-paired | Base | 12 | 0.041 | 0.170 | 0.397 | 1.136 |
| hard-speed-paired | LG-C3 | 12 | 0.111 | 0.255 | 0.582 | 1.423 |
| measured-near | Base | 6 | 0.116 | 0.123 | 0.347 | 0.822 |
| measured-near | LG-C3 | 6 | 0.229 | 0.305 | 0.230 | 0.854 |
| measured-speed | Base | 12 | 0.098 | 0.185 | 0.416 | 1.153 |
| measured-speed | LG-C3 | 12 | 0.188 | 0.292 | 0.624 | 1.463 |
| Total | Base | 55 | 0.000 | 0.143 | 0.358 | 2.165 |
| Total | LG-C3 | 55 | 0.000 | 0.259 | 0.478 | 2.296 |

### Paired outcome changes

Fifteen pairs differed. LG-C3 avoided the Base collision in `moving_person_crossing`, collided in `u_turn_corridor`, and stalled in 13 close starts that Base passed.

| Group | Scenario | Round | Base | LG-C3 |
|---|---|---:|---|---|
| hard-near | head_on_person_corridor_gap | 1 | Pass | Stuck |
| hard-near | head_on_person_corridor_gap | 2 | Pass | Stuck |
| hard-near | head_on_person_corridor_gap | 3 | Pass | Stuck |
| hard-near | head_on_person_corridor_gap | 4 | Pass | Stuck |
| hard-near | head_on_person_corridor_gap | 5 | Pass | Stuck |
| hard-near | head_on_person_wide_right | 1 | Pass | Stuck |
| hard-near | head_on_person_wide_right | 3 | Pass | Stuck |
| hard-near | head_on_person_wide_right | 4 | Pass | Stuck |
| hard-near | head_on_person_wide_right | 5 | Pass | Stuck |
| hard-original | moving_person_crossing | 1 | Collision | Pass |
| hard-original | u_turn_corridor | 1 | Pass | Collision |
| measured-near | head_on_person_corridor_gap | 1 | Pass | Stuck |
| measured-near | head_on_person_corridor_gap | 2 | Pass | Stuck |
| measured-near | head_on_person_corridor_gap | 3 | Pass | Stuck |
| measured-near | head_on_person_wide_right | 2 | Pass | Stuck |

### First 0.10 m steering at center_box

Distances are from the first 0.10 m lateral deviation to the box’s front face, measured along the straight route. The calculation interpolates between the two pose samples around the threshold.

| Group | Round | Base steering m | LG-C3 steering m |
|---|---:|---:|---:|
| hard-original | 1 | 1.508 | 2.613 |
| hard-speed-paired | 1 | 1.660 | 2.586 |
| hard-speed-paired | 2 | 0.864 | 2.396 |
| hard-speed-paired | 3 | 1.292 | 2.619 |
| measured-speed | 1 | 1.572 | 2.467 |
| measured-speed | 2 | 1.335 | 2.440 |
| measured-speed | 3 | 1.313 | 2.464 |
| Mean of pairs where both passed and crossed | 7 | 1.363 | 2.512 |

## bag_1920 snapshots

Commands are the raw initial `evalControl` outputs from the first paired seed. Flow and endpoints are in the robot frame, where positive y is left. † denotes a standalone field probe in a frame where the live scorer used the clear-route fast path. The reverse scale column always shows the value used by the live scorer. The weighted 2.5 s trajectory includes the initial pose and 50 predicted poses. The audit checks interpolated motion against the 1.10 × 0.57 m padded rectangle and the reconstructed hard cells. The sampled gap column reports the minimum over discrete poses. [Bag data and geometry](offline/bag_metrics.csv) · [Standalone flow probe](offline/exp-snapshot-poses.csv.flow_stats)

A stalled snapshot qualifies as clean exit motion if the rollout moves at least 0.35 m rearward in net direction, reduces geodesic distance, ends at least 0.15 m clear of raw obstacle points, and passes both sweep checks. The displacement and raw clearance cutoffs come from the earlier bag diagnosis. This is a measure of initial escape motion in a frozen map.

| Time s | Field active | Unit flow (forward, left) | Cosine | Reverse scale | Base initial vx, vy, wz | LG-C3 initial vx, vy, wz | LG-C3 end x, y m | Padded sweep · sampled min gap m | Clean exit motion |
|---:|---|---|---:|---:|---|---|---|---|---|
| 40 | No | (-0.069, -0.998) † | -0.0686 † | 1.0000 | (+0.098, -0.042, +0.062) | (+0.098, -0.042, +0.062) | (+0.206, -0.107) | clear · 0.209 | — |
| 44 | No | (-0.658, -0.753) † | -0.6583 † | 1.0000 | (+0.085, -0.171, +0.231) | (+0.085, -0.171, +0.231) | (+0.039, -0.050) | clear · 0.158 | — |
| 52 | No | (-0.835, -0.550) † | -0.8351 † | 1.0000 | (+0.064, +0.017, -0.015) | (+0.064, +0.017, -0.015) | (+0.000, -0.000) | clear · 0.058 | No |
| 60 | No | (-0.842, -0.539) † | -0.8425 † | 1.0000 | (+0.043, +0.001, -0.001) | (+0.042, +0.001, -0.000) | (+0.015, +0.003) | clear · 0.064 | No |
| 68 | Yes | (-0.822, -0.569) | -0.8223 | 0.1777 | (+0.004, +0.024, +0.136) | (-0.044, +0.003, +0.003) | (-0.111, +0.094) | clear · 0.044 | No |
| 108 | Yes | (-0.988, +0.157) | -0.9876 | 0.0124 | (+0.254, +0.041, +0.067) | (+0.140, -0.039, -0.133) | (-0.005, +0.008) | clear · 0.054 | — |
| 114 | Yes | (-1.000, -0.019) | -0.9998 | 0.0002 | (+0.060, -0.055, -0.016) | (-0.008, -0.023, +0.176) | (-0.130, +0.030) | clear · 0.027 | No |
| 120 | Yes | (-1.000, +0.020) | -0.9998 | 0.0002 | (+0.012, +0.006, -0.016) | (-0.014, +0.028, -0.008) | (-0.032, -0.134) | clear · 0.067 | No |
| 126 | Yes | (+0.942, -0.336) | +0.9418 | 1.0000 | (-0.029, -0.047, +0.045) | (+0.006, -0.003, +0.122) | (+0.155, +0.026) | clear · 0.156 | No |

All nine LG-C3 padded sweeps were clear. **Zero of six stalled rollouts qualified as clean exits.** At 52 and 60 s, the projected route had about 0.33 m of native hard-cell clearance, exceeding the 0.285 m trigger radius. The standalone flow pointed rear-right in both frames, while the live scorer kept the polyline and full reverse penalty. At 68, 114, and 120 s the flow did reduce the reverse penalty. Net displacement reached only 0.13–0.15 m. At 126 s the finer grid exposed a forward geodesic connection to the seed, and the rollout ended 0.155 m ahead. [Projected route clearance](logs/snapshot-route-clearance.log) · [Per-frame rollout metrics](offline/bag_metrics.csv)
