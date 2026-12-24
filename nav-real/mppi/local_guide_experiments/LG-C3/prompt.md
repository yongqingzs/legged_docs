# Task: LG-C3 — Blocked-Triggered 10 cm Geodesic Field + Flow-Aligned Backward Penalty (no speed gate, no F3)

You are executing an isolated round-2 A/B engineering experiment. DO NOT modify `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` or `/home/jazzy/Workspace/task_ws/src/inspection_bringup`. Work strictly inside `/home/jazzy/Workspace/algor_ws/analysis/local_guide_c3/`.

## Context from Round 1
In round 1:
- `LG-C` (`20 cm` geodesic field) showed **great early avoidance** (`24/24` on speed scenarios, `+57% ~ +71%` clearance) and found an escape flow in **9/9** `bag_1920` snapshots (including **EpA & EpB dead-end pockets**, pointing rearward/rear-right!), **but** failed `0/16` close-obstacle starts (`20 cm` max-pooling swallowed narrow gaps) and slightly missed the closed-loop latency gate.
- Meanwhile, `bag_1920_diag` proved that in EpA & EpB pockets, `backward_penalty` (`+4.94` pts) fights against backing out even when the only collision-free route goes rearward!

## Goal — The Most Principled Unified Design
Combine three clean, non-patchy mathematical ideas in `RouteProgressCritic`:
1. **Fast path on clear routes**: scan forward path geometrically (no speed threshold!). When completely clear, run normal `scoreRoute()` (SIMD-batched projection, zero field build overhead).
2. **10 cm native-inflated geodesic field when blocked**: when the forward path has a hard obstacle within `lookahead_distance`, build the `10 cm` (`120×120`) bucket-queue Dijkstra field (inflated from native `5 cm` cells so narrow gaps stay open!) and score trajectories using continuous `D_geo(x, y)`.
3. **Flow-aligned backward penalty (NO `rear_recovery` / F3 state machine!)**:
   - Compute the unit geodesic descent direction `d_flow` at the robot's pose (averaged over immediate clear neighbors or short chain, smoothed to avoid noise).
   - Compute `alignment = d_flow · heading` (`cos` of angle between geodesic escape flow and robot forward axis).
   - Smoothly modulate the backward-velocity penalty:
     - When `d_flow` points forward (`alignment >= 0`), keep full `backward_penalty` (never needlessly reverse in open space!).
     - When `d_flow` points behind the robot (`alignment < 0`, e.g., inside a pocket/dead-end where the shortest collision-free route to the goal goes backward!), smoothly scale `backward_penalty` down by `max(0, 1 + alignment)` (or similar smooth ramp to `0` at `-180°`).
   - **No dwell timer, no fixed 1.0 m rear corridor check, no mode-switch state machine!** The math itself simply stops penalizing reverse motion when the collision-free geodesic flow itself requires reversing!

## Hard Constraints
1. **Base commit**: `860ea26` (pure `MC3`). Keep `MC3` untouched for hard collision.
2. **NO speed gate**, NO `detourReference()`, NO `rear_recovery` / `F3`.
3. **Generic & clean**: works for Omni/DiffDrive/Ackermann. No `d1m`, `nav2`, or robot-specific hacks in new code/comments.
4. **Compute hard gate**: `p50` and `p95` solve latency (`evalControl`) must be `<=` Base (`860ea26`) both offline AND in closed loop.
5. **Resource isolation (strict)**:
   - Use ONLY CPUs `4–7` (`4-5` with DDS domain `340`, `6-7` with DDS domain `341`).
   - Do NOT touch CPUs `0–3`, `8–19`, or DDS domains outside `340–341`.

## Setup
1. Clone two isolated copies of `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` at `860ea26`: `base-source` and `exp-source`.
2. Reuse the simulation harness from `/home/jazzy/Workspace/algor_ws/analysis/multicircle_f3_mc3/sim/` and `build_release.sh`.
3. Reference `/home/jazzy/Workspace/algor_ws/analysis/local_guide_c/exp.diff` and `/home/jazzy/Workspace/algor_ws/analysis/local_guide_a/exp.diff` (read-only) for implementation lessons.
4. Add unit tests in `test/critics_tests.cpp` covering:
   - Clear route -> fast path (`scoreRoute`), zero field build.
   - Blocked route at high speed (> 0.6 m/s) -> geodesic field active (no speed gate).
   - Narrow gap passability (`~0.8 m` gap with `0.57 m` padded robot remains connected).
   - Forward geodesic flow keeps full `backward_penalty`; rearward geodesic flow (pocket/dead-end) smoothly reduces `backward_penalty` so backing out beats stopping!
   - Unreachable goal graceful fallback.

## Required Verification & Outputs
Produce `/home/jazzy/Workspace/algor_ws/analysis/local_guide_c3/summary.md` and `exp.diff`, containing:
1. **Release build & CTest** (all C++ targets & integration tests; exact counts).
2. **Offline CPU 4 paired cold-start latency**: 600 paired solves (`evalControl`, 900×50×2), `p50/p95` vs Base, plus standalone field build time (`p50/p95/max ms`).
3. **Closed-loop `cmd_vel` 57-pair matrix** (CPUs `4–5`/DDS `340`, `6–7`/DDS `341`): Pass/Collision/Stuck/Timeout/Error, `p50/p95`, differing pairs, and early-avoidance metrics (min clearance, mean/max lateral deviation, and `center_box` first 0.10 m steering distance).
4. **`bag_1920` offline snapshot evaluation** (`t=40, 44, 52, 60, 68, 108, 114, 120, 126 s`): flow vector, `alignment = cos(angle)`, effective backward penalty scale, initial `(vx, vy, wz)`, **AND whether the 2.5 s weighted rollout cleanly escapes the stalled pockets (`52, 60, 68, 114, 120, 126 s`) with padded-footprint sweep check!**

Keep your final message concise with key numbers and links to `summary.md` and `exp.diff`.
