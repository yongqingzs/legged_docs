# Task: LG-A — Lightweight Local Collision-Free Guide Path (no speed gate)

You are executing an isolated A/B engineering experiment. DO NOT modify `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` or `/home/jazzy/Workspace/task_ws/src/inspection_bringup`. Work strictly inside `/home/jazzy/Workspace/algor_ws/analysis/local_guide_a/`.

## Goal
Replace the `enter_speed_ <= 0.35` / `exit_speed_ >= 0.65` speed-gated detour in `RouteProgressCritic` with a **clean, generic, stateless/low-hysteresis geometric Local Guide Path** so the robot steers around obstacles *earlier* (1.5–2.5 m ahead) instead of driving right up to the obstacle before avoiding.

## Hard Constraints
1. **Base commit**: `860ea26` (pure `MC3` 3-circle ESDF collision check). Keep `MC3` untouched for hard collision.
2. **NO speed gate**: completely remove `enter_speed_ <= 0.35` / `exit_speed_ >= 0.65` logic from the detour trigger.
3. **Generic & clean**: works for Omni/DiffDrive/Ackermann. No `d1m`, `nav2`, or robot-specific hacks in new code/comments.
4. **Compute hard gate**: `p50` and `p95` solve latency (`evalControl`) must be `<=` Base (`860ea26`). Empty/unblocked routes must pay essentially zero search overhead.
5. **No patchy workarounds**: no `rear_recovery` / `F3`.

## Setup
1. Clone two isolated copies of `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` at `860ea26`:
   - `base-source` (read-only baseline)
   - `exp-source` (your implementation)
2. Reuse the simulation harness from `/home/jazzy/Workspace/algor_ws/analysis/multicircle_f3_mc3/sim/` and `build_release.sh` (adapt paths/ports/CPUs/DDS domains to this directory).
3. **Resource isolation (strict)**:
   - Use ONLY CPUs `0–3` (`0-1` with DDS domain `300`, `2-3` with DDS domain `301`).
   - Do NOT touch CPUs `4–19` or DDS domains outside `300–301`.

## Design for LG-A
In `RouteProgressCritic`:
1. **Geometric trigger only** (no speed threshold):
   - Check forward path cells along `path` up to a configurable distance (e.g., `blockage_distance`, default `3.0 m` or `lookahead_distance`).
   - If the forward path is clear of hard obstacles, use the normal `scoreRoute()` immediately (**zero graph search overhead**).
2. **Lightweight 2D Local A* guide** when blocked:
   - Run an 8-connected A* on a **downsampled local costmap** (e.g., 2× or 3× downsampling -> `10 cm` or `15 cm` cells, `120×120` or `80×80` grid) to keep single-search time `< 0.5–1.0 ms`.
   - Mark cells impassable if hard obstacle within the robot's inscribed radius (+ small margin, e.g. half-cell/resolution). Avoid marking the start cell impassable if the robot is barely grazing padding — find the nearest clear start cell within a tiny radius if needed.
   - Goal: first clear waypoint on the forward path beyond the blockage (within local map & lookahead).
   - Add small soft penalty near obstacles (using cell cost or simple neighbor check) so the guide bends smoothly around corners instead of hugging lethal edges.
   - **Topology consistency (anti-flip)**: if the previous frame had a valid guide path, apply a tiny bonus/bias or accept the new side only if it improves cost meaningfully (e.g. >10–15% shorter), preventing left/right oscillation near head-on obstacles.
   - Downsample/simplify the resulting A* path to a compact polyline of segments (`segments`) and feed it into `scoreReference()` (try `RunningProgress` or terminal progress — document what works cleanly).
   - Keep `iteration == 0` caching per `solve_sequence` so MPPI iterations reuse the exact same guide polyline.
3. Add clean unit tests in `test/critics_tests.cpp` covering:
   - Clear forward path -> zero guide triggered, matches baseline behavior.
   - Blocked forward path at **high speed (> 0.6 m/s)** -> guide still triggers immediately (proving no speed gate).
   - Head-on obstacle with wider space on one side -> guide routes around the open side.
   - Completely blocked/no-path -> graceful fallback without crash or NaN.

## Required Verification & Outputs
Produce `/home/jazzy/Workspace/algor_ws/analysis/local_guide_a/summary.md` and `exp.diff` (diff of `exp-source` vs `860ea26`), containing:
1. **Release build & CTest**: all test targets passing (record counts).
2. **Offline CPU 0 paired cold-start latency**: 600 paired solves (`evalControl`, 900×50×2), compare `p50` and `p95` vs Base (`860ea26`). Also report standalone A* search time (p50/p95/max ms) on blocked frames.
3. **Closed-loop `cmd_vel` 57-pair matrix** (same 5 scenario groups as `multicircle_f3_mc3`, Base `860ea26` vs `LG-A`, CPUs `0–1`/DDS `300` and `2–3`/DDS `301`):
   - Pass/Collision/Stuck/Timeout/Error counts per group and total (same stuck definition: 4 s window displacement < 0.10 m).
   - `p50/p95` wall-clock solve time (`evalControl`).
   - Exact list of any pair where Base and `LG-A` differ.
   - **Early-avoidance metric**: for passing runs in obstacle scenarios, compare minimum obstacle clearance during approach and mean/max lateral deviation from original path (to verify earlier, smoother avoidance).
4. **`bag_1920` offline snapshot evaluation** using `/home/jazzy/Workspace/algor_ws/analysis/bag_1920_diag/bag_1920_diag.npz`:
   - Report on approach frames (`t=40, 44, 108 s`) and stalled frames (`52, 60, 68, 114, 120, 126 s`) whether a collision-free guide path is found, which side it chooses, and what the chosen trajectory's initial velocity `(vx, vy, wz)` is compared to Base.

Keep your final message concise with key numbers and links to `summary.md` and `exp.diff`.
