# U 形迷宫沿路径弧长推进与窄槽堵塞触发实验记录

- **基线版本**：`gmppi_local_planner` `v0.2.1`（`91cf9f6`）
- **实机数据包**：`mppi_vel_1224_1312`（`t=52.07 s` 导出快照 `maze_snapshot_1312.json`）
- **回归快照**：`narrow_snapshot_1043.json`（见 `../narrow_collision_experiments/`）
- **最终合入 commit**：`8bf92ef`（`fix: 改为沿路径弧长推进、收紧窄槽堵塞触发并修复全部 lint`）

## 1. 问题诊断
1. **隔墙直线目标吸引（主因）**：`lookahead_distance: -1.0` 展开为 `5.5 m`。在 U 形迷宫中，`(5.58, -8.42)` 隔着双层墙位于机器人左后方 `+124.4°`。原 `RouteProgressCritic::scoreRoute()` 使用终端到该点的直线欧氏距离和直线朝向：
   - 沿走廊往南直走 `0.60 m/s` 反而罚分（`+74.69`）
   - 原地停住（`+54.10`）/ 原地左转（`+45.15`）/ 轻微倒车（`+54.54`）得分更优
   - 导致机器人原地卡死 26 s 直至触发 `no_progress` 重规划。
2. **窄槽误报堵塞**：`firstRouteBlockage()` 的触发半径为 `inscribed_radius + 1.25 * res = 0.3475 m`，在前方 `min_obs_dist = 0.325 m` 的可通行横向窄槽处误报堵塞，每次求解都白跑一次失败的 `GuideGrid` + A\* 搜索。
3. **`furthest_idx` 单调滚雪球（隐藏问题）**：原生 `findPathFurthestReachedPoint()` 按顺序遍历 900 条采样轨迹并从上一条最大值开始搜索，单条穿墙轨迹会把整批 `furthest_idx` 从 `35` 拉跳到回返段 `136`。

## 2. 隔离 A/B 实验对比（`900 × 50` 轨迹，200 轮）

| 指标 | Baseline (`v0.2.1`) | `ARC-ROUTE` | `ARC-BLOCKAGE` |
|---|---:|---:|---:|
| 改动规模 | — | 2 文件，`+312 / -176` | 2 文件，`+222 / -177` |
| 功能单测 | 157/157 | 158/158 + adapter 1/1 | 160/160 |
| `maze_1312` 误报 `planGuide` | 200 / 200 | 未改 | **0 / 200** |
| `narrow_1043` 误报 `planGuide` | 200 / 200 | 未改 | **0 / 200** |
| `updateGuide()` p50/p95 (`maze`) | 0.091 / 0.098 ms | — | **0.021 / 0.021 ms** |
| `updateGuide()` p50/p95 (`narrow`) | 0.375 / 0.390 ms | — | **0.012 / 0.012 ms** |
| `maze_1312` p50/p95 | 0.268 / 0.276 ms | 0.062 / 0.069 ms（仅 `scoreRoute`） | **0.097 / 0.105 ms**（全流程） |
| `narrow_1043` p50/p95 | 0.445 / 0.461 ms | 0.065 / 0.073 ms（仅 `scoreRoute`） | **0.091 / 0.095 ms**（全流程） |
| `open_straight` p50/p95 | 0.156 / 0.162 ms | 0.033 / 0.035 ms（仅 `scoreRoute`） | **0.068 / 0.071 ms**（全流程） |

### 迷宫探针（`ARC-BLOCKAGE`，越低越好）
- `FWD 0.60`: `40.73` < `FWD 0.40`: `45.26` < `FWD 0.20`: `49.80` < `FWD 0.15`: `50.94` < `STOP/TURN`: `54.38` < `BACK 0.15`: `61.83` < `BACK 0.25`: `66.80`

## 3. 最终合入内容（`8bf92ef`）
1. 合入 **`ARC-BLOCKAGE`**：
   - `scoreRoute()` 与 `scoreGuide()` 共享 `ReferencePath` + SIMD 分段投影算子，合并共线碎线段；
   - `scoreRoute()` 改为沿参考路径弧长推进 + 投影段局部切线朝向；
   - `firstRouteBlockage()` 触发半径收紧为 `hypot(inscribed_radius, 0.5 * sample_spacing)`。
2. 合入 **`ARC-ROUTE` 的 `furthestRoutePoint()`**：逐 rollout 终点独立匹配最近路径点，避免单条穿墙轨迹污染整批 `furthest_idx`。
3. 修复全部 **`cpplint`（10 处）与 `uncrustify`（9 文件）** 问题：
   - CTest `21/22` 通过（`160/160` 功能单测 + `cpplint` + `uncrustify` 全绿；唯一失败 `xmllint` 因离线无法访问 `download.ros.org` 的 XSD）。

## 4. 目录内容
- `maze_snapshot_1312.json`：U 形迷宫基准快照
- `merged_8bf92ef.patch`：最终合入 commit 补丁
- `ARC-ROUTE/`：`ARC-ROUTE` 隔离实验 prompt、报告与摘要
- `ARC-BLOCKAGE/`：`ARC-BLOCKAGE` 隔离实验 prompt、报告、patch 与摘要
