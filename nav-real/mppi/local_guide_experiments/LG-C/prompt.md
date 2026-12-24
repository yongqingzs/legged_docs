# Task: LG-C — Continuous Geodesic Cost-to-Go Field (no speed gate, no mode switch)

You are executing an isolated A/B engineering experiment. DO NOT modify `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` or `/home/jazzy/Workspace/task_ws/src/inspection_bringup`. Work strictly inside `/home/jazzy/Workspace/algor_ws/analysis/local_guide_c/`.

## Goal
Explore the most mathematically unified, mode-switch-free approach to early obstacle avoidance in `RouteProgressCritic`: replace Euclidean distance-to-goal/segment with a **local 2D Geodesic Cost-to-Go Field (Dijkstra / wavefront)** computed from the forward lookahead goal on a coarse local grid. No `enter_speed_ <= 0.35` gate, and no brittle `detour` vs `route` state switch!

## Hard Constraints
1. **Base commit**: `860ea26` (pure `MC3` 3-circle ESDF collision check). Keep `MC3` untouched for hard collision.
2. **NO speed gate**: completely remove `enter_speed_ <= 0.35` / `exit_speed_ >= 0.65` logic and `detourReference()`.
3. **Generic & clean**: works for Omni/DiffDrive/Ackermann. No `d1m`, `nav2`, or robot-specific hacks in new code/comments.
4. **Compute hard gate**: `p50` and `p95` solve latency (`evalControl`) must be `<=` Base (`860ea26`). Because O(1) grid lookup replaces O(segments) per-point loop across `900 × 50` poses, this should be *as fast or faster* than Base!
5. **No patchy workarounds**: no `rear_recovery` / `F3`.

## Setup
1. Clone two isolated copies of `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` at `860ea26`:
   - `base-source` (read-only baseline)
   - `exp-source` (your implementation)
2. Reuse the simulation harness from `/home/jazzy/Workspace/algor_ws/analysis/multicircle_f3_mc3/sim/` and `build_release.sh` (adapt paths/ports/CPUs/DDS domains to this directory).
3. **Resource isolation (strict)**:
   - Use ONLY CPUs `8–11` (`8-9` with DDS domain `320`, `10-11` with DDS domain `321`).
   - Do NOT touch CPUs `0–7`, `12–19`, or DDS domains outside `320–321`.

## Design for LG-C
In `RouteProgressCritic`:
1. **Unified Local Geodesic Field**:
   - At `iteration == 0` (cached per `solve_sequence`), pick the forward lookahead goal on the path (first valid/clear point near `lookahead_distance`).
   - Downsample the local `12 × 12 m` costmap (`240×240`, `5 cm`) to a coarse grid (e.g., `15 cm` -> `80×80 = 6,400` cells, or `20 cm` -> `60×60 = 3,600` cells).
   - Mark coarse cells blocked if lethal/unknown overlaps (conservatively check with robot inscribed radius or max over footprint-scale block so narrow impassable cracks don't leak geodesic flow).
   - **Fast path when clear**: if straight-line / forward path segment is completely obstacle-free, skip Dijkstra and use standard `scoreRoute()` (zero overhead on open corridors), OR run the ultra-cheap `60×60` Dijkstra only when forward path has an obstacle within `lookahead_distance`. Verify which is faster and cleaner.
   - Run 8-connected Dijkstra from the lookahead goal (add mild proximity cost near obstacles if helpful so geodesic flows smoothly around corners, not scraping walls).
   - Optional slight backward-motion handling: keep `backward_penalty` reasonable so forward detour flows strongly win over backing up, while in dead-ends/pockets (like `EpA`/`EpB`) note whether the geodesic field naturally points around/out of the pocket!
   - **Evaluation (`O(1)` per pose)**: for each trajectory's terminal (or sampled) poses, look up bilinear-interpolated `D_geo(x, y)` (normalized by `progress_scale`). If a pose is in an unreachable/blocked coarse cell, assign high cost (fallback to large finite penalty).
2. Also double-check that `scoreGoal()` (when `near_goal`) continues to work unchanged.
3. Add clean unit tests in `test/critics_tests.cpp` covering:
   - Open space: geodesic cost monotonically decreases toward the goal.
   - Wall / U-pocket obstacle: a trajectory going *around* the wall scores strictly better than a trajectory driving straight toward the wall face (opposite of Euclidean distance!).
   - Works identically at high speed (> 0.6 m/s) and low speed (no speed gate).
   - Unreachable / invalid goal gracefully falls back without crash or NaN.

## Required Verification & Outputs
Produce `/home/jazzy/Workspace/algor_ws/analysis/local_guide_c/summary.md` and `exp.diff` (diff of `exp-source` vs `860ea26`), containing:
1. **Release build & CTest**: all test targets passing (record counts).
2. **Offline CPU 8 paired cold-start latency**: 600 paired solves (`evalControl`, 900×50×2), compare `p50` and `p95` vs Base (`860ea26`). Also report standalone Dijkstra field build time (p50/p95/max ms).
3. **Closed-loop `cmd_vel` 57-pair matrix** (same 5 scenario groups as `multicircle_f3_mc3`, Base `860ea26` vs `LG-C`, CPUs `8–9`/DDS `320` and `10–11`/DDS `321`):
   - Pass/Collision/Stuck/Timeout/Error counts per group and total (same stuck definition: 4 s window displacement < 0.10 m).
   - `p50/p95` wall-clock solve time (`evalControl`).
   - Exact list of any pair where Base and `LG-C` differ.
   - **Early-avoidance metric**: minimum obstacle clearance during approach and mean/max lateral deviation from original path.
4. **`bag_1920` offline snapshot evaluation** using `/home/jazzy/Workspace/algor_ws/analysis/bag_1920_diag/bag_1920_diag.npz` on approach frames (`t=40, 44, 108 s`) and stalled frames (`52, 60, 68, 114, 120, 126 s`): does the geodesic field guide cleanly around the obstacle/pocket, which direction does the lowest-cost flow point, and what is the initial `(vx, vy, wz)` vs Base?

Keep your final message concise with key numbers and links to `summary.md` and `exp.diff`.
