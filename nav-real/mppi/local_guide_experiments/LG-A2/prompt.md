# Task: LG-A2 — Refined Local 2D A* Guide (wider pocket budget, smoother steering, dynamic-obstacle robustness)

You are executing an isolated round-2 A/B engineering experiment. DO NOT modify `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` or `/home/jazzy/Workspace/task_ws/src/inspection_bringup`. Work strictly inside `/home/jazzy/Workspace/algor_ws/analysis/local_guide_a2/`.

## Context from Round 1
In round 1 (`LG-A`, see `/home/jazzy/Workspace/algor_ws/analysis/local_guide_a/summary.md`):
- **WIN**: passed **both** offline (`7.270 / 7.854 ms` vs `8.238 / 9.166 ms`) and closed-loop (`7.785 / 12.620 ms` vs `8.446 / 13.422 ms`) latency gates (`-0.661 / -0.802 ms` faster in closed loop!), passed **16/16** `near` starts, **24/24** speed scenarios, **144/144** C++ tests, **started steering at `2.15 m` in `center_box` (vs Base `1.30 m`)**, and found a clear left-side guide on all `EpA` frames (`t=40–68 s`).
- **Remaining weaknesses in `LG-A`**:
  1. In `bag_1920`, `EpB` frames (`t=108–126 s`) reported `No local path` because the tight search cost bound (`1.25 × local_lookahead`) gave up too early on wider pockets.
  2. Closed-loop had 1 extra collision on `moving_person_crossing` (`54/57` vs Base `55/57`).
  3. On some approach runs (`hard-original`), minimum clearance was slightly lower than Base (`0.139` vs `0.190 m`) because the guide polyline hugged obstacle corners tightly.

## Goal
Refine `LG-A`'s clean geometric 2D A* guide to fix those 3 exact weaknesses while keeping **zero speed gate**, **pure `MC3`**, and **faster-than-Base latency**!

## Hard Constraints
1. **Base commit**: `860ea26` (pure `MC3`). Keep `MC3` untouched for hard collision.
2. **NO speed gate**, NO `rear_recovery` / `F3`.
3. **Generic & clean**: works for Omni/DiffDrive/Ackermann. No `d1m`, `nav2`, or robot-specific hacks in new code/comments.
4. **Compute hard gate**: `p50` and `p95` solve latency (`evalControl`) must be `<=` Base (`860ea26`) both offline AND in closed loop.
5. **Resource isolation (strict)**:
   - Use ONLY CPUs `8–11` (`8-9` with DDS domain `350`, `10-11` with DDS domain `351`).
   - Do NOT touch CPUs `0–7`, `12–19`, or DDS domains outside `350–351`.

## Design for LG-A2
Start from `/home/jazzy/Workspace/algor_ws/analysis/local_guide_a/exp.diff` (read-only reference) applied cleanly to a fresh clone of `860ea26`:
1. **Node-budgeted search instead of overly tight `1.25×` length cap**:
   - Allow A* to detour around wider pockets (up to e.g. `2.0–2.5×` local lookahead with a bounded node expansion cap so worst-case latency stays strictly `< 0.5 ms`).
   - If the rejoin target itself is inside the blockage or far away, pick the first clear forward path point within the local map.
2. **Corner clearance & smoother guidance**:
   - Increase the soft obstacle-proximity penalty slightly in the A* cost (so the guide bends *wider* around corners instead of scraping obstacle edges, without closing narrow gaps!) — check that `16/16` `near` starts remain clear and passing!
   - Keep line-of-sight simplification + SIMD-batched segment projection.
   - Keep the consecutive-solve side-bias hysteresis to avoid flipping sides on dynamic/head-on obstacles.
3. **Check `moving_person_crossing` & `bag_1920` `EpB` (`108–126 s`)**:
   - Verify whether `LG-A2` keeps `55+/57` (no regression on `moving_person_crossing`), improves minimum approach clearance, and finds a clean detour guide on more of the `bag_1920` snapshots (especially `EpA 40–68 s` and `EpB 108–126 s`).
   - Also keep `LG-A2`'s `test/critics_tests.cpp` unit tests covering high-speed triggering, narrow-gap passability, wider-pocket detour (beyond `1.25×` lookahead), and graceful fallback.

## Setup
1. Clone two isolated copies of `/home/jazzy/Workspace/algor_ws/src/mppi_local_planner` at `860ea26`: `base-source` and `exp-source`.
2. Reuse the simulation harness from `/home/jazzy/Workspace/algor_ws/analysis/multicircle_f3_mc3/sim/` and `build_release.sh`.

## Required Verification & Outputs
Produce `/home/jazzy/Workspace/algor_ws/analysis/local_guide_a2/summary.md` and `exp.diff`, containing:
1. **Release build & CTest** (all C++ targets & integration tests; exact counts).
2. **Offline CPU 8 paired cold-start latency**: 600 paired solves (`evalControl`, 900×50×2), `p50/p95` vs Base, plus standalone A* + full guide evaluation time (`p50/p95/max ms`).
3. **Closed-loop `cmd_vel` 57-pair matrix** (CPUs `8–9`/DDS `350`, `10–11`/DDS `351`): Pass/Collision/Stuck/Timeout/Error, `p50/p95`, differing pairs, and early-avoidance metrics (min clearance, mean/max lateral deviation, and `center_box` first 0.10 m steering distance).
4. **`bag_1920` offline snapshot evaluation** (`t=40, 44, 52, 60, 68, 108, 114, 120, 126 s`): guide status, side, min disc clearance, guide length, and initial `(vx, vy, wz)` vs Base.

Keep your final message concise with key numbers and links to `summary.md` and `exp.diff`.
