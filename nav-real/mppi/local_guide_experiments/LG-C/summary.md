# LG-C · Continuous local geodesic cost-to-go

Base and LG-C are isolated Release checkouts at `860ea26`. The three-circle ESDF hard-collision critic is byte-identical across arms. LG-C removes the speed thresholds, hysteresis, detour reference, and measured-speed input that supported that gate. `scoreGoal()` retains the baseline position and yaw scoring. [Patch](exp.diff)

On the first scored iteration of a solve, the critic max-pools the 5 cm costmap to 20 cm cells and blocks tiles containing lethal, inscribed-inflated, or unknown cells. It excludes centers within the inscribed radius of occupied tiles and the map boundary, and disallows diagonal traversal between blocked neighbors. It seeds the wavefront from the first clear path point at or ahead of the lookahead distance, falling back to a clear point before the horizon when necessary. Integer edge costs of 10 and 14 approximate axial and diagonal distances, and a bucket queue keeps expansion costs bounded by the local grid.

Each rollout is scored using 75% terminal and 25% mean sampled geodesic distance with the existing lookahead normalization. Queries interpolate across connected cells and return a finite high cost for blocked, out-of-map, or disconnected poses. The optional heading cost follows a descending edge, and the existing reverse-velocity penalty remains at 1.5 for this comparison. The field runs on clear and obstructed routes using one scoring rule. The exposed `running_progress_weight` replaces the original polyline `path_align_weight`. Both experiment configs use the same control limits and effective actuator thresholds. [Base configuration](sim/config/Base.yaml) · [LG-C configuration](sim/config/LG-C.yaml)

## Release and CTest

Both Release builds succeeded. The C++ test targets all passed. Full CTest recorded three failures per arm.

| Scope | Base passed | LG-C passed |
|---|---:|---:|
| C++ CTest targets | 14/14 | 14/14 |
| C++ test cases | 144/144 | 140/140 |
| Critic test cases | 53/53 | 49/49 |
| Route progress test cases | 13/13 | 9/9 |
| Full CTest targets | 19/22 | 19/22 |
| Adapter integration cases in the full suite | 36/38 | 37/38 |

Both arms reported the same existing `cpplint` and `uncrustify` findings. Base’s path-blending and optimizer-fallback assertions passed on a focused rerun. LG-C’s braking-corridor assertion at 0.30 m/s failed again on the focused rerun, and Base passed that case. The fixture disables the terrain critic to exercise the downstream braking clamp. LG-C’s route field still sees the obstacle under that fixture. The integration runner used an isolated copy of the fixture with DDS domain 320. [Base full CTest](logs/ctest-base.log) · [LG-C full CTest](logs/ctest-exp.log) · [Base integration recheck](logs/base-integration-recheck.log) · [LG-C integration recheck](logs/exp-integration-recheck.log)

## Paired cold-start latency on CPU 8

Both arms ran the same 12 bag fixtures with 900 trajectories × 50 steps × 2 iterations. Each timed `evalControl` followed an optimizer reset and used the matching seed across arms with asynchronous noise regeneration disabled. Each frame had four warm-up solves and 25 timed solves per batch. The second batch reversed the arm order. p50 is the median and p95 uses nearest rank. [600 paired solves](offline/paired_solves.csv)

| Arm | Successful solves | p50 ms | p95 ms |
|---|---:|---:|---:|
| Base | 600/600 | 10.305 | 11.792 |
| LG-C | 600/600 | 9.344 | 10.118 |
| LG-C − Base | | −0.960 | −1.674 |

**Offline latency gate passed.** LG-C was 9.3% faster at p50 and 14.2% faster at p95. Standalone field construction, including pooling, footprint-radius exclusion, seed search, and Dijkstra, took **0.115 / 0.122 / 0.134 ms** at p50/p95/max over 600 builds. The timed experiment uses the same field construction on clear and obstructed routes. [Field samples, batch 1](offline/exp-1-poses.csv.field_ms) · [Batch 2](offline/exp-2-poses.csv.field_ms)

## Closed-loop cmd_vel matrix

The inherited five groups ran as 57 paired comparisons. Each pair ran on the same lane, alternating arm order across cases. CPUs 8–9 used DDS domain 320 and CPUs 10–11 used domain 321, with localhost discovery and adjusted RTPS port allocation. A run is stuck when every position in the last 4 s remains within 0.10 m of the window’s first pose. Wall-clock latency counts pooled calls to `evalControl` during simulation. Approach samples have at most 2.5 m of geometric footprint clearance to the nearest solid obstacle. Lateral deviation measures distance to the original path polyline. Collision is recorded as zero clearance. [Per-run data](metrics.csv) · [Run log](logs/matrix.log)

The matrix completed all 114 runs in 599.8 s. **The closed-loop latency gate failed.** LG-C added 0.199 ms at p50 and 0.097 ms at p95. Both arms collided in `fast_head_on_person` and got stuck in `stacked_floor_goal`. LG-C improved one `center_box` repeat and stalled in all 16 close obstacle starts that Base passed.

| Group | Arm | Pass | Collision | Stuck | Timeout | Error | Solves | p50 ms | p95 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| hard-near | Base | 10 | 0 | 0 | 0 | 0 | 569 | 7.620 | 10.880 |
| hard-near | LG-C | 0 | 0 | 10 | 0 | 0 | 463 | 8.207 | 12.252 |
| hard-original | Base | 15 | 1 | 1 | 0 | 0 | 1505 | 7.656 | 12.137 |
| hard-original | LG-C | 15 | 1 | 1 | 0 | 0 | 2070 | 7.767 | 12.228 |
| hard-speed-paired | Base | 11 | 0 | 1 | 0 | 0 | 1171 | 7.151 | 11.592 |
| hard-speed-paired | LG-C | 12 | 0 | 0 | 0 | 0 | 1708 | 6.930 | 12.121 |
| measured-near | Base | 6 | 0 | 0 | 0 | 0 | 352 | 7.696 | 11.997 |
| measured-near | LG-C | 0 | 0 | 6 | 0 | 0 | 284 | 7.668 | 9.341 |
| measured-speed | Base | 12 | 0 | 0 | 0 | 0 | 1195 | 7.133 | 11.744 |
| measured-speed | LG-C | 12 | 0 | 0 | 0 | 0 | 1758 | 7.435 | 11.153 |
| Total | Base | 54 | 1 | 2 | 0 | 0 | 4792 | 7.375 | 11.829 |
| Total | LG-C | 39 | 1 | 17 | 0 | 0 | 6283 | 7.574 | 11.926 |

### Approach clearance and lateral deviation

Mean lateral deviation is pooled over approach samples. Mean minimum clearance averages each run’s minimum over runs with approach samples. Higher clearance in the two near groups coincided with LG-C stopping short of the obstacle.

| Group | Arm | Runs with approach | Min gap m | Mean of run-min gaps m | Mean lateral m | Max lateral m |
|---|---|---:|---:|---:|---:|---:|
| hard-near | Base | 10 | 0.085 | 0.107 | 0.309 | 0.749 |
| hard-near | LG-C | 10 | 0.230 | 0.305 | 0.102 | 0.239 |
| hard-original | Base | 15 | 0.000 | 0.127 | 0.289 | 2.186 |
| hard-original | LG-C | 15 | 0.000 | 0.256 | 0.347 | 1.388 |
| hard-speed-paired | Base | 12 | 0.050 | 0.176 | 0.336 | 1.067 |
| hard-speed-paired | LG-C | 12 | 0.188 | 0.301 | 0.632 | 1.451 |
| measured-near | Base | 6 | 0.109 | 0.125 | 0.343 | 0.802 |
| measured-near | LG-C | 6 | 0.230 | 0.305 | 0.095 | 0.238 |
| measured-speed | Base | 12 | 0.088 | 0.189 | 0.382 | 1.154 |
| measured-speed | LG-C | 12 | 0.191 | 0.297 | 0.637 | 1.454 |
| Total | Base | 55 | 0.000 | 0.148 | 0.332 | 2.186 |
| Total | LG-C | 55 | 0.000 | 0.289 | 0.474 | 1.454 |

### Pairs with different outcomes

| Group | Scenario | Round | Base | LG-C |
|---|---|---:|---|---|
| hard-near | head_on_person_corridor_gap | 1 | Pass | Stuck |
| hard-near | head_on_person_corridor_gap | 2 | Pass | Stuck |
| hard-near | head_on_person_corridor_gap | 3 | Pass | Stuck |
| hard-near | head_on_person_corridor_gap | 4 | Pass | Stuck |
| hard-near | head_on_person_corridor_gap | 5 | Pass | Stuck |
| hard-near | head_on_person_wide_right | 1 | Pass | Stuck |
| hard-near | head_on_person_wide_right | 2 | Pass | Stuck |
| hard-near | head_on_person_wide_right | 3 | Pass | Stuck |
| hard-near | head_on_person_wide_right | 4 | Pass | Stuck |
| hard-near | head_on_person_wide_right | 5 | Pass | Stuck |
| hard-speed-paired | center_box | 3 | Stuck | Pass |
| measured-near | head_on_person_corridor_gap | 1 | Pass | Stuck |
| measured-near | head_on_person_corridor_gap | 2 | Pass | Stuck |
| measured-near | head_on_person_corridor_gap | 3 | Pass | Stuck |
| measured-near | head_on_person_wide_right | 1 | Pass | Stuck |
| measured-near | head_on_person_wide_right | 2 | Pass | Stuck |
| measured-near | head_on_person_wide_right | 3 | Pass | Stuck |

## Bag 1920 frozen snapshots

The terrain layer reconstruction matched every 5 cm cell in the archived fixtures. Initial commands are the raw `evalControl` outputs from the first timed paired seed. Flow vectors are body-frame offsets after following approximately 0.75 m of the lowest-cost cell chain. Positive x is forward and positive y is left. Padded-grid sweep uses the rectangular padded footprint and interpolation between optimized poses. [Per-frame metrics](offline/bag_metrics.csv) · [Flow traces](offline/exp-1-poses.csv.flow)

| Time s | Phase | Flow Δx, Δy m | Base vx, vy, wz | LG-C vx, vy, wz | LG-C 2.5 s rollout |
|---:|---|---|---|---|---|
| 40 | approach | (-0.082, -0.678) | (+0.098, -0.042, +0.062) | (-0.026, -0.043, -0.111) | clear, 0.291 m min gap, end (+0.000, -0.000) m |
| 44 | approach | (-0.547, -0.509) | (+0.085, -0.171, +0.231) | (-0.021, -0.127, +0.168) | hit, 0.000 m min gap, end (+0.008, -0.016) m |
| 52 | stalled | (-0.729, -0.580) | (+0.064, +0.017, -0.015) | (+0.005, +0.101, +0.035) | clear, 0.058 m min gap, end (-0.032, +0.127) m |
| 60 | stalled | (-0.724, -0.583) | (+0.043, +0.001, -0.001) | (+0.067, -0.007, +0.034) | clear, 0.075 m min gap, end (-0.050, +0.274) m |
| 68 | stalled | (-0.610, -0.370) | (+0.004, +0.024, +0.136) | (-0.076, +0.051, +0.051) | hit, 0.000 m min gap, end (+0.015, +0.031) m |
| 108 | approach | (-0.872, +0.152) | (+0.254, +0.041, +0.067) | (+0.160, +0.026, +0.011) | clear, 0.030 m min gap, end (-0.022, +0.008) m |
| 114 | stalled | (-1.002, -0.030) | (+0.060, -0.055, -0.016) | (+0.082, -0.066, -0.020) | clear, 0.065 m min gap, end (-0.110, -0.119) m |
| 120 | stalled | (-0.985, +0.016) | (+0.012, +0.006, -0.016) | (-0.078, +0.042, +0.084) | clear, 0.004 m min gap, end (-0.112, -0.138) m |
| 126 | stalled | (-0.995, +0.023) | (-0.029, -0.047, +0.045) | (-0.024, -0.021, +0.127) | clear, 0.086 m min gap, end (-0.074, -0.073) m |

The field reaches its seed in all nine frames. Its centerline stays at least 0.300 m from the nearest occupied fine-grid square at the sampled centers. For EpA it points right at 40 s and rear-right from 44 through 68 s. For EpB it points mainly rearward, with an initial left component at 108 s. The stalled EpB paths require about 15.1–15.4 m of centerline travel around the pocket to reach the seed.

The initial controller rollouts did not complete either escape. EpA at 52 and 60 s initially moved left while the field pointed rear-right. EpB at 114, 120, and 126 s ended behind the start but moved only 0.105–0.178 m. Independent padded-footprint checks found contacts in LG-C’s weighted rollouts at 44 and 68 s and in none of Base’s nine weighted rollouts.

