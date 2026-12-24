# Task: LG-B — Local Guide Path + Two-Stage Soft Clearance Gradient (no speed gate)

You are executing an isolated A/B engineering experiment. DO NOT modify `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` or `/home/jazzy/Workspace/task_ws/src/inspection_bringup`. Work strictly inside `/home/jazzy/Workspace/algor_ws/analysis/local_guide_b/`.

## Goal
Combine **two principled, complementary mechanisms** to make MPPI avoid obstacles *earlier and smoother*:
1. In `RouteProgressCritic`: replace `enter_speed_ <= 0.35` / `exit_speed_ >= 0.65` with a **lightweight geometric Local Guide Path** (2D downsampled A*, triggered only when forward path is blocked, zero overhead when clear).
2. In `Terrain25DCritic`: reuse the **already-computed ESDF `lethal_distances_`** to add a **gentle outer clearance guidance slope** beyond the tight safety margin, giving MPPI a continuous early-steering gradient at `0.42–1.05 m` from obstacles without making hard collision stricter.

## Hard Constraints
1. **Base commit**: `860ea26` (pure `MC3` 3-circle ESDF collision check). Keep `MC3` untouched for hard collision.
2. **NO speed gate**: completely remove `enter_speed_ <= 0.35` / `exit_speed_ >= 0.65` logic.
3. **Generic & clean**: works for Omni/DiffDrive/Ackermann. No `d1m`, `nav2`, or robot-specific hacks in new code/comments.
4. **Compute hard gate**: `p50` and `p95` solve latency (`evalControl`) must be `<=` Base (`860ea26`). Do NOT add a second distance-field pass — reuse `lethal_distances_` with a larger `limit` (only checked inside `sample_clearance`).
5. **No patchy workarounds**: no `rear_recovery` / `F3`.

## Setup
1. Clone two isolated copies of `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` at `860ea26`:
   - `base-source` (read-only baseline)
   - `exp-source` (your implementation)
2. Reuse the simulation harness from `/home/jazzy/Workspace/algor_ws/analysis/multicircle_f3_mc3/sim/` and `build_release.sh` (adapt paths/ports/CPUs/DDS domains to this directory).
3. **Resource isolation (strict)**:
   - Use ONLY CPUs `4–7` (`4-5` with DDS domain `310`, `6-7` with DDS domain `311`).
   - Do NOT touch CPUs `0–3`, `8–19`, or DDS domains outside `310–311`.

## Design for LG-B
1. **`RouteProgressCritic` (geometric local A* guide)**:
   - Pure geometric trigger: scan forward path up to `blockage_distance` (default `3.0 m`). If clear, use normal `scoreRoute()` (zero graph search).
   - If blocked: run 8-connected A* on a downsampled local grid (`10 cm` or `15 cm` cells) using inscribed radius (+ small margin), aiming at the first clear forward path point beyond the blockage. Small obstacle-proximity penalty for smooth corner bending; mild hysteresis/topology bias if previous guide exists. Cache per `solve_sequence` at `iteration == 0`.
2. **`Terrain25DCritic` (two-stage soft clearance, zero extra ESDF pass)**:
   - Keep existing inner safety margin (`clearance_margin`, default `0.42 m`, weight `clearance_weight`) unchanged for close safety.
   - Add an optional gentle outer guidance layer (e.g., `outer_clearance_margin`, default `0.95 m` or `1.00 m`, low `outer_clearance_weight`, e.g., `0.8–1.5`, linear or mild quadratic ramp between `margin` and `outer_margin`).
   - Check performance: expanding `limit` in `computeClearance` is still a single 2-pass chamfer over `240×240` once per frame (`iteration == 0`). Make sure per-pose soft check skips the outer lookup immediately when `center_distance >= outer_clearance_reach`.
   - Note: keep outer weight small enough that narrow doorways (`~0.8–1.0 m` wide) remain cleanly passable!
3. Add clean unit tests in `test/critics_tests.cpp` covering:
   - Guide triggers at high speed (> 0.6 m/s) when forward path is blocked; silent when clear.
   - Outer clearance produces a smooth, strictly monotonic gradient between `margin` and `outer_margin`, zero beyond `outer_margin`, and does NOT trigger hard collision.
   - Narrow-gap passability sanity check (outer layer does not overpower path progress in a clear centered corridor).

## Required Verification & Outputs
Produce `/home/jazzy/Workspace/algor_ws/analysis/local_guide_b/summary.md` and `exp.diff` (diff of `exp-source` vs `860ea26`), containing:
1. **Release build & CTest**: all test targets passing (record counts).
2. **Offline CPU 4 paired cold-start latency**: 600 paired solves (`evalControl`, 900×50×2), compare `p50` and `p95` vs Base (`860ea26`). Also report A* search time on blocked frames.
3. **Closed-loop `cmd_vel` 57-pair matrix** (same 5 scenario groups as `multicircle_f3_mc3`, Base `860ea26` vs `LG-B`, CPUs `4–5`/DDS `310` and `6–7`/DDS `311`):
   - Pass/Collision/Stuck/Timeout/Error counts per group and total (same stuck definition: 4 s window displacement < 0.10 m).
   - `p50/p95` wall-clock solve time (`evalControl`).
   - Exact list of any pair where Base and `LG-B` differ.
   - **Early-avoidance metric**: minimum obstacle clearance during approach and mean/max lateral deviation from original path.
4. **`bag_1920` offline snapshot evaluation** using `/home/jazzy/Workspace/algor_ws/analysis/bag_1920_diag/bag_1920_diag.npz` on approach frames (`t=40, 44, 108 s`) and stalled frames (`52, 60, 68, 114, 120, 126 s`): guide path status, chosen side, and initial `(vx, vy, wz)` vs Base.

Keep your final message concise with key numbers and links to `summary.md` and `exp.diff`.
