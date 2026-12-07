## 主要局限与潜在风险

### 1. “补丁式演进”导致控制链路复杂且参数耦合重

`follower_holonomic.cpp` 内同时存在多套状态切换逻辑：

- `omni`
- `turn_preferred`
- `turn_feasible`
- `feasibleGuidance`
- `shortPreviewActive`
- `stairCapability`

多套逻辑相互交织，四层限速机制又相互叠加，导致调参和问题定位的复杂度较高。当实际速度受到限制时，需要结合 `speed_debug` 日志判断究竟是哪一层限速机制首先触发。

### 2. 离散原语库与纯跟踪转向之间存在固有张力

除直线连续纠偏外，弯道与绕障仍然依赖离散运动原语。

而 `continuousTurnPlanning` 的滞后系数仅为 `1.1f`（`~/Workspace/algor_ws/src/local_planner/src/planner/planner_scoring.cpp:240-241`）。

因此，在以下场景中容易出现候选跳变或模式切换抖动：

- 障碍物边缘附近；
- `|targetDir| ≈ 60°` 的模式切换阈值附近。

### 3. 无横移与高阻尼条件下的低速/原地调整成本

当 `|vx| > 1.0` 时，系统会将 `vy` 限制为 `0`，同时 `canEnterPath` 会过滤入口角较大的路径。

如果狭窄通道内实测速度下降不够快，可能短暂出现：

- 可选候选数量骤减；
- 局部规划失去有效候选；
- 进一步触发停障或阻塞。

### 4. 对里程计速度反馈高度敏感

以下能力判断均高度依赖 `/odometry_horizon.twist` 中的 `measuredLinearX`：

- `availableLateral`
- `availableYaw`
- `stoppingSpeedLimit`

同时，型号基线配置中：

```yaml
odomTimestampCheckEn: false
```

关闭了时间戳年龄检查。

因此，如果端侧里程计偶发卡顿或延迟，可能导致运动能力包络判断失真，进而影响局部规划的速度与运动约束决策。

---

## 四、针对 D1M-A 的建议

### 1. 核对两处配置细节

**（1）登阶横移上限**

配置文件：

`~/Workspace/task_ws/src/inspection_bringup/config/models/d1m/navigation/param_d1m_local_planner.yaml:17`

其中：

```yaml
turn_stair_max_lateral_speed: 0.0
```

而 `local_planner/config/d1m_turn_feasible.yaml` 中对应配置为：

```yaml
turn_stair_max_lateral_speed: 0.5
```

如果 D1M-A 在登阶步态下需要进行小幅横向纠偏，建议确认是否需要在 `robot_v3.yaml` 中显式覆盖该值。

**（2）`curvatureDecelGain` 与 `turn_path_braking_decel` 的配合**

当前 `robot_v3.yaml` 已将：

- `curvatureDecelGain` 放宽到 `1.5`，以提升弯道通过性；
- `turn_path_braking_decel` 设置为 `1.0 m/s²`；
- `turn_path_response_delay` 设置为 `0.35 s`。

如果端侧出现“进弯前或临近障碍前降速偏晚/偏早”的问题，建议优先录制：

`/path_follower/speed_debug`

重点观察以下信号：

- `speed_after_curvature_mps`
- `speed_after_preview_mps`
- `speed_after_steering_mps`
- `pathSpeedLimit`

通过信号变化判断哪一层限速机制首先触发，再单独微调对应层参数，避免盲目调整多个参数。

### 2. 关注 offroad 模型减速度与 `turn_path_braking_decel` 的落差

`param_d1m_local_planner.yaml` 中：

```yaml
offroad:
  maxDecelX: 6.6
```

而当前相关速度限制采用的减速度参数为：

| 机制 | 减速度 |
|---|---:|
| `offroad.maxDecelX` | 6.6 m/s² |
| `previewSpeedLimit` 使用的 `min(maxDecelX, maxAccelX)` | 1.2 m/s² |
| `stoppingSpeedLimit` | 1.0 m/s² |

这是一种相对保守的设计。

但如果实机在 `1.5~2.0 m/s` 巡航时频繁出现“提前刹车”，建议在确认实测刹车距离安全的前提下：

1. 适当上调 `turn_path_braking_decel`，例如调整至 `1.2~1.5 m/s²`；
2. 核实实机实际控制延迟是否小于 `0.35 s`。

### 3. 高速过弯/绕障抖动时重点排查两个方面

**（1）检查横移限制是否长时间生效**

订阅：

`/path_follower/debug`

重点关注以下调试信号：

| 索引 | 信号 | 关注内容 |
|---|---|---|
| `[12]` | `turnActive` | 转向模式是否处于激活状态 |
| `[13]` | 横移被裁剪 | 横移指令是否被限制 |
| `[14]` | 可用横速上限 | 当前允许的最大横向速度 |

重点确认是否由于实测前向速度未及时下降至 `1.0 m/s` 以下，导致横移长时间被锁定为 `0`。

**（2）检查连续转向规划与原路径组之间的切换**

重点关注 `localPlanner` 在：

```text
|targetDir| ≈ 60°
```

附近，是否频繁在 `continuousTurnPlanning` 与原路径组之间切换。

如果存在频繁切换，说明当前模式选择机制可能对目标方向变化过于敏感，需要进一步检查切换阈值及滞后机制。

### 4. 长期架构建议

目前 `local_planner` 已经通过较多启发式规则，弥补了“离散运动原语 + 无碰撞验证的单纯跟踪”之间的能力鸿沟。

如果后续 D1M 还需要继续提升高速窄通道通行和动态避障表现，建议逐步收敛 `follower_holonomic.cpp` 中的模式分支，考虑以下两个方向：

**方向一：统一约束下的前瞻曲率-速度规划**

逐步将现有多套模式分支和限速机制收敛为统一的前瞻曲率-速度规划框架，降低状态切换和参数耦合带来的复杂度。

**方向二：引入轻量级局部轨迹优化**

考虑引入轻量级局部轨迹优化，在统一优化框架中同时考虑：

- `vx / vy / wz` 之间的耦合运动约束；
- 机器人运动学与动力学约束；
- 机器人足迹与障碍物之间的碰撞约束；
- 轨迹可行性与速度连续性。

逐步替代当前多层启发式规则和补丁式限速叠加机制，提升高速窄通道和动态避障场景下的规划稳定性与运动连续性。
