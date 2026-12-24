# Task: LG-C2 — 10 cm Native-Inflated Continuous Geodesic Field (no speed gate, no mode switch)

You are executing an isolated round-2 A/B engineering experiment. DO NOT modify `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` or `/home/jazzy/Workspace/task_ws/src/inspection_bringup`. Work strictly inside `/home/jazzy/Workspace/algor_ws/analysis/local_guide_c2/`.

## Context from Round 1
In round 1 (`LG-C`, see `/home/jazzy/Workspace/algor_ws/analysis/local_guide_c/summary.md`):
- The `20 cm` max-pooled geodesic field achieved **0.115 ms** build time, **-0.96 / -1.67 ms** offline cold-start speedup, **24/24** on speed scenarios with **+57% to +71% obstacle clearance**, and found an escape direction in **9/9** `bag_1920` snapshots.
- **HOWEVER**, it failed **0/16** close-obstacle (`near`) starts because `20 cm` max-pooling + inscribed radius exclusion swallowed the narrow start-area gap!
- Meanwhile, `LG-A` proved that **native `5 cm` inflation mapped onto a `10 cm` grid** preserves narrow gaps and passes **16/16** `near` starts.

## Goal
Fix `LG-C`'s coarse-grid narrow-gap bug by building the geodesic field on a **`10 cm` grid with native `5 cm` cell inflation** (using a tight bucket-queue Dijkstra), keeping the mathematically unified **no speed gate, no mode switch** design!

## Hard Constraints
1. **Base commit**: `860ea26` (pure `MC3`). Keep `MC3` untouched for hard collision.
2. **NO speed gate**, NO `detourReference()`, NO `rear_recovery` / `F3`.
3. **Generic & clean**: works for Omni/DiffDrive/Ackermann. No `d1m`, `nav2`, or robot-specific hacks in new code/comments.
4. **Compute hard gate**: `p50` and `p95` solve latency (`evalControl`) must be `<=` Base (`860ea26`) both offline AND in closed loop.
   - Tip: reuse the SIMD/flat-array pattern and only evaluate what is needed; measure standalone field build time (`10 cm` `120×120` bucket queue should still be ~0.2–0.5 ms). If unconditional rebuild is slightly slower in closed loop, check whether skipping rebuild when the forward path is completely clear (while keeping the same unified geodesic API/tests) keeps closed-loop `p50/p95 <= Base` — report clearly!
5. **Resource isolation (strict)**:
   - Use ONLY CPUs `0–3` (`0-1` with DDS domain `330`, `2-3` with DDS domain `331`).
   - Do NOT touch CPUs `4–19` or DDS domains outside `330–331`.

## Design for LG-C2
Reference `/home/jazzy/Workspace/algor_ws/analysis/local_guide_c/exp.diff` and `/home/jazzy/Workspace/algor_ws/analysis/local_guide_a/exp.diff` (read-only) for lessons learned.
1. Clone two isolated copies of `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` at `860ea26`: `base-source` and `exp-source`.
2. Reuse the simulation harness from `/home/jazzy/Workspace/algor_ws/analysis/multicircle_f3_mc3/sim/` and `build_release.sh`.
3. In `RouteProgressCritic`:
   - Build a **`10 cm` (`120×120`) geodesic cost-to-go field** using **native `5 cm` obstacle inflation** (inscribed radius + small cell margin, preserving narrow gaps like `head_on_person_corridor_gap`!).
   - If the robot's own coarse cell barely grazes the inflated border on a close start, allow connecting from the nearest clear neighbor within a small radius so gradients don't collapse to a flat high-cost plateau.
   - Use bucket-queue 8-connected Dijkstra with anti-corner-cutting diagonal rule and mild obstacle-proximity cost.
   - Seed from the first clear forward path point at/ahead of `lookahead_distance` (with fallback before horizon).
   - Score rollouts with bilinear-interpolated `D_geo(x, y)` (e.g., 75% terminal + 25% sampled mean, or tuned cleanly — verify both `near` and `speed` groups!).
   - Keep `scoreGoal()` unchanged for `near_goal`.
4. Add unit tests in `test/critics_tests.cpp` covering:
   - Open space monotonic geodesic decrease.
   - Wall / U-pocket obstacle: going around beats facing wall.
   - Narrow gap passability (`~0.8 m` gap with `0.57 m` padded width remains connected and navigable!).
   - Identical behavior at high (> 0.6 m/s) and low speed.
   - Unreachable/invalid goal graceful fallback.

## Required Verification & Outputs
Produce `/home/jazzy/Workspace/algor_ws/analysis/local_guide_c2/summary.md` and `exp.diff`, containing:
1. **Release build & CTest** (all C++ targets & integration tests; record exact counts).
2. **Offline CPU 0 paired cold-start latency**: 600 paired solves (`evalControl`, 900×50×2), `p50/p95` vs Base, plus standalone field build time (`p50/p95/max ms`).
3. **Closed-loop `cmd_vel` 57-pair matrix** (CPUs `0–1`/DDS `330`, `2–3`/DDS `331`): Pass/Collision/Stuck/Timeout/Error, `p50/p95`, differing pairs, and early-avoidance metrics (min clearance, mean/max lateral deviation, and `center_box` first 0.10 m steering distance).
4. **`bag_1920` offline snapshot evaluation** (`t=40, 44, 52, 60, 68, 108, 114, 120, 126 s`): flow vector, side, initial `(vx, vy, wz)`, and padded-footprint sweep check of the 2.5 s rollout vs Base.

Keep your final message concise with key numbers and links to `summary.md` and `exp.diff`.
