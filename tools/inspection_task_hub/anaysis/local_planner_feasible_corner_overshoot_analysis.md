# 局部规划 `turn_feasible` 模式拐弯超调分析与改进方案

- **分析数据集**：`/home/robot/bags/global_replan_20261203_174405`（本地副本：[global_replan_20261203_174405](file:///home/jazzy/Workspace/algor_ws/analysis/global_replan_20261203_174405)）
- **配置与代码基线**：[d1m_turn_feasible.yaml](file:///home/jazzy/Workspace/algor_ws/src/local_planner/config/d1m_turn_feasible.yaml)、`local_planner`（`planner_*` / `follower_*` / `turn_path_tracking.hpp`）
- **分析日期**：2026-12-03

---

## 一、数据集运行概览与超调现象

数据集总时长 `140.1 s`（38,946 条消息），`pathFollower` 全程处于 `turn_feasible` 模式（5,989 帧，`effective_max_speed_mps = 2.20 m/s`，`stair_capability_active = false`，`/robot_gait_state = 3`）。

部分弯道（如 `t=88.5~91.5 s` 的 Ep 8）表现正常（`CTE = 0.097 m`），但多个高速入弯处出现明显超调（车体冲过弯口后再急刹转向），不符合预期：

| 场景编号 | 时间窗口 (s) | 弯道类型 | 最大横向偏差 (CTE) | 入弯前速度 (m/s) | 典型表现 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Ep 5** | `36.68 ~ 41.27` | 90° 右转 | **+1.361 m** (`t=39.26 s`) | 2.18 | 直冲至弯口后急刹转向 |
| **Ep 7** | `61.07 ~ 64.57` | 90° 右转 | **+0.679 m** (`t=63.37 s`) | 2.22 | 刚减速转向又退回直行原语，重新加速冲过弯口 |
| **Ep 3** | `14.67 ~ 19.11` | 45° 左转 | **-0.520 m** (`t=16.31 s`) | 2.19 | 入弯前减速偏晚，高速切弯外漂 |
| **Ep 4** | `26.96 ~ 29.67` | 90° 左转 | **-0.384 m** (`t=29.58 s`) | 2.26 | 左转前退回直行/右偏原语并重新加速 |
| **Ep 11** | `117.16 ~ 119.32` | 90° 右转 | **-0.303 m** (`t=119.32 s`) | 2.22 | 高速入弯后急转 |
| **Ep 8（正常对照）** | `88.16 ~ 90.27` | 90° 右转 | **+0.097 m** (`t=88.95 s`) | 2.17 | 提前 `1.5~2.0 m` 切入 `grp=128->127->126` 并降至 `1.14 m/s` |

---

## 二、根因分析

通过对齐 `/odometry_horizon`、`/plan`、`/local_path`、`/free_paths`、`/terrain_map`、`/local_planner/direction_debug` 与 `/path_follower/speed_debug`，超调由以下 4 个机制耦合引起：

1. **高速下 `canEnterPath()` 锁死单方向 + 未裁剪 `4.0 m` 碰撞范围淘汰转向原语**
   - [d1m_turn_feasible.yaml](file:///home/jazzy/Workspace/algor_ws/src/local_planner/config/d1m_turn_feasible.yaml#L13) 配置 `turn_lateral_zero_above_speed: 1.0`。车速 `> 1.0 m/s` 且角速度接近 0 时，[planner_scoring.cpp](file:///home/jazzy/Workspace/algor_ws/src/local_planner/src/planner/planner_scoring.cpp#L110-L120) 的 `canEnterPath()` 仅放行正前方 `rotDir=18`（`entry_candidates = 343`，其余 35 个旋转方向全部淘汰）。
   - 同时 [planner_search.cpp](file:///home/jazzy/Workspace/algor_ws/src/local_planner/src/planner/planner_search.cpp#L113) 在 `continuousTurnPlanning` 下设置 `cropCandidateByGoal = false`，所有原语均按完整 `pathRange = 4.0 m` 做碰撞检测。
   - 在窄通道或拐角外墙前（如 Ep 5 `t=37.70 s` 左右墙距 `+0.83 m / -0.76 m`、Ep 7 `t=62.40 s`、Ep 4 `t=28.30 s`），`rotDir=18` 内的转向原语（`grp=126~128` 或 `130~132`）因 `4.0 m` 末端碰到侧墙或弯外障碍物被淘汰，只剩下直行组 `grp=129`。

2. **`grp=129` 前段直线盲区 + `previewSpeedLimit` 仅看局部路径，导致不降速甚至重新加速**
   - `grp=129` 中前 `1.3~1.5 m` 为直线的原语（如 `p=147`, `p=179`, `p=195`）在 `directionPreviewDistance ≈ 1.4 m` 处的 `previewBearing = 0°`，与纯直行无异，在 Ep 4 左转前（`tdir = +34.2°`）甚至选中了尾段右偏 `-27.6°` 的 `p=147`。
   - 选中 `grp=129` 后，[follower_holonomic.cpp](file:///home/jazzy/Workspace/algor_ws/src/local_planner/src/follower/follower_holonomic.cpp#L172-L196) 中的 `previewSpeedLimit()` 仅评估当前发布的 `/local_path` 曲率（`raw_curvature_inv_m = 0.00`），完全感知不到前方 `/plan` 的 90° 拐角，导致速度维持或跳回 `2.20 m/s`（Ep 7 `t=62.40 s` 从 `1.67` 跳回 `2.20 m/s`；Ep 4 `t=28.30~28.70 s` 从 `1.20` 加速回 `1.88 m/s`）。

3. **`LocalGoal_callback` 将局部目标锚定在拐角，`targetDir` 延迟跳变**
   - [planner_goals.cpp](file:///home/jazzy/Workspace/algor_ws/src/local_planner/src/planner/planner_goals.cpp#L233-L278) 中 `lookaheadScale = 0.6`（`2.4 m`）、`goalRatioThre = 1.1`。接近 90° 弯道时，越过拐角后路径积分/欧氏距离比超过 `1.1`，局部目标被钉在拐角处（`goal_distance_m` 缩至 `0.73~1.22 m`）。
   - `targetDir` 长期维持在 `12°~35°`，直到车体到达或越过拐角顶点才瞬间跳变（Ep 5：`-39.0° -> -76.6°`；Ep 7：`-29.2° -> -63.2°`；Ep 4：`+35.3° -> +65.3°`），`continuousTurnPlanning`（`|targetDir| <= 60°`）突然关闭，车体以高速冲过拐角后急刹转向。

4. **次要因素：`cmd_vel_guard` 短时断流**
   - Ep 3（`t=16.98~17.34 s`）和 Ep 4（`t=28.68~28.96 s`）出现约 `0.3 s` 的 `localization_unavailable -> path_empty -> lidar_ok`，短暂切断输出（Ep 5、Ep 7 未触发）。

---

## 三、改进方案

在不破坏 `turn_feasible` 物理约束（`canEnterPath`、`availableLateral`、`availableYaw`）的前提下，围绕“**提前感知全局弯道并降速 -> 解锁高速转向入口 -> 消除弯前直行退化**”实施以下 3 项核心改进：

### 1. 基于全局参考路径（`referenceLine`）的弯前主动前瞻限速（核心）
- **位置**：[planner_search.cpp](file:///home/jazzy/Workspace/algor_ws/src/local_planner/src/planner/planner_search.cpp#L66-L101)、[follower_holonomic.cpp](file:///home/jazzy/Workspace/algor_ws/src/local_planner/src/follower/follower_holonomic.cpp#L165-L196)、`goal_state` 通信结构。
- **方案**：
  - `Planner::prepareSearch()` 已经在 `adjacentRange + 1.0 = 5.0 m` 前向窗口内提取了体坐标系全局参考折线 `referenceLine`。
  - 直接复用 `local_tracking::previewSpeedLimit()`（或对 `referenceLine` 折线拐角计算等效曲率与制动包络 $v \le \sqrt{v_{\text{bend}}^2 + 2 a_{\text{dec}} s}$），在**选路之前**就根据全局路径前方的弯道计算弯前安全速度上限 `referenceSpeedLimit`。
  - 通过 `/local_planner/goal_state`（或跟随器速度上限字段）将该上限传给 `pathFollower`，与现有的 `previewLimit` 取 `std::min`。
- **预期效果**：即使局部路径因障碍暂时选为直行 `grp=129`，车体仍会在距 90° 拐角 `2.5~4.0 m` 处平滑减速至弯道物理安全速度（`<= 1.0 m/s`），彻底杜绝 `2.2 m/s` 直冲弯口。

### 2. 降速解锁转向入口 + 修复 `grp=129` 评分盲区
- **位置**：[planner_scoring.cpp](file:///home/jazzy/Workspace/algor_ws/src/local_planner/src/planner/planner_scoring.cpp#L110-L173)。
- **方案**：
  1. **自然解锁 `canEnterPath()`**：由方案一在入弯前将车速降至 `<= 1.0 m/s` 后，按 `turn_lateral_zero_above_speed: 1.0` 的物理定义，`availableLateral` 恢复为 `0.5 m/s`，`canEnterPath()` 自动放行相邻旋转方向，不再死锁在 `rotDir=18` 的 343 条路径中。
  2. **修复前直后弯原语的方向盲区**：在 `continuousTurnPlanning` 评分时，对于前段直线、后段分叉的原语，不能仅用单一近点 `previewBearing` 判定 `dirDiff`；当 `|targetDir|` 较大或参考路径即将拐弯时，应额外检查原语远端方向与 `targetDir` 的符号一致性（避免左转弯前选出尾段右偏的原语，如 Ep 4 的 `p=147`）。

### 3. 优化弯前局部碰撞评估长度，避免 `4.0 m` 外墙误杀弯内转向原语
- **位置**：[planner_search.cpp](file:///home/jazzy/Workspace/algor_ws/src/local_planner/src/planner/planner_search.cpp#L113) 及碰撞评估逻辑。
- **方案**：
  - 当 `LocalGoal_callback()` 因 `goalRatioThre` 将局部目标锚定在拐角处（`goal_distance_m` 显著小于 `pathRange`）且 `referenceLine` 前方存在大转角时，不应无差别要求所有 `rotDir=18` 原语在 `4.0 m` 全长上均无碰撞。
  - 允许按安全拐角裕度长度（如 `std::min(pathRange, std::max(minPathRange, relativeGoalDis + 0.8))`）评估并裁剪转向候选，避免拐角外侧墙体提前把弯内正常转向原语全部淘汰。

### 4. 工程验证闭环
- 顺带排查 Ep 3 / Ep 4 中 `cmd_vel_guard` 偶发 `0.3 s` `localization_unavailable -> path_empty` 的上游时间戳抖动。
- 使用本次数据集（重点对比 Ep 5、Ep 7、Ep 4 与正常对照组 Ep 8）建立回放测试与单元测试，确认：
  1. Ep 5 / Ep 7 / Ep 4 在入弯前 `2~3 m` 主动减速至 `<= 1.0 m/s`，不再退回 `grp=129` 直冲；
  2. Ep 8 等原本正常的弯道保持平滑贴线（`CTE ~ 0.1 m`）；
  3. 最终在 D1M-A 实机验证拐弯超调消除效果。
