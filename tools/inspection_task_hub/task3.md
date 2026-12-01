## cross 问题
1. ~/task_ws/src 是任务调度、平台交互相关模块，~/nav_t_ws/src 是导航栈
2. @/home/jazzy/jazzy_ws/src/data/261126 是我录制的两次撞车的数据集
3. CYVET-A TANK-A 分别是两个型号的机器人；CYVET 是四足机器人、TANK 是轮式机器人
4. CYVET-A TANK-A 都搭载我现有导航栈，都使用 omni 绕障模式
5. 这两个机器人分别在 local_3、local_4 两个数据集撞车
请分析相关原因，并简要描述。

## inspection_bringup restart 问题
1. ~/task_ws/src 是任务调度、平台交互相关模块，~/nav_t_ws/src 是导航栈
2. 这些模块现在本地，但其实正常是部署在端侧上
3. inspection_bringup/scripts/manage_inspection_services.sh restart system 会导致 navigation 模块崩溃; 但先 stop 再 start 就不会
4. restart 我发现已经返回完成，但新模块有时其实还没启动
请分析原因，并简要说明

## local_planner 停障逻辑
1. ~/task_ws/src 是任务调度、平台交互相关模块，~/nav_t_ws/src 是导航栈
2. local_planner 有停障、绕障两种模式
3. 现在 local_planner 启用停障模式有问题
- 其实前面有通道(通道两侧有障碍物，但中间空间比较大)可以走，local_planner 直接卡住不走
- 理论上"停障"定义不能这样
请分析，并简要说明

## 0.3.17
我本地(drive_ws task_ws nav_t_ws)的这些模块，只要是今天或晚于最新 tag 有 commit 提交的(需要先检查是否和远程一致，如果远程更新则需先拉取 dev)，
1. 先将 main/master/jazzy 合并 dev/jazzy_dev 的最新提交(使用 git merge) (有的模块只有 main/master/jazzy 主分支)
2. 给合并后 main/master/jazzy 主分支最新 commit 打上 tag "v0.3.17"(tag 说明 "261127 尝试解决 task_hub 各种阻塞问题; 云台推流地址等加入 bringup 统一管理; 尝试解决 nav_bridge x30 充电退出超时上层未响应问题.")，并推送 origin 远程

## local_planner
1. ~/task_ws/src 是任务调度、平台交互相关模块，~/nav_t_ws/src 是导航栈，~/drive_ws/src 是驱动相关模块
2. local_planner 似乎很难解决前面有动态障碍物横穿的问题，对于 turn_feasible、omni 等模式都是
3. /home/jazzy/nav_t_ws/analysis 下有我录制的一些数据集，没有横穿场景，但或许对你有帮助
请分析横穿问题对 local_planner 是否难解决(我说难解决不要作为你的先验，你需要自己判断）。如果确实，说明为什么横穿难解决。简要并举例说明。

## dev-obstacle-stop
在 D1M-A 上的 local_planner 增加并拉取 origin 的 dev-obstacle-stop 分支
- D1M-A: ssh cat@172.1.6.7(密码: cat)
- 拉取前先 "export http_proxy=http://127.0.0.1:17897
export https_proxy=http://127.0.0.1:17897"
- key:   (临时使用，不要写入持久化)

## FHZN-C 重规划有问题
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. FHZN-C 上有任务调度等模块；X30-C 上有导航栈等
4. 导航栈有全局重规划功能(局部规划被持续堵塞一定时间，默认为 20s，会触发全局重规划)
5. FHZN-C 15:22 左右下发导航任务，发现全局重规划没有触发成功(狗在门前晃荡了 1min，没有触发重规划)
6. 根据现场人员说法: 41 号点重规划成功了，54 号点在堵塞处晃悠了 10 多分钟，但最终是别人来开了门才进去
- FHZN-C: ssh cat@121.41.75.74 -p 20011(密码: cat)
- X30-C: ssh cat@192.168.2.99(密码: cat，需要经过 FHZN-C 跳转)
请分析原因，并简要说明
1. 为什么重规划不成功？
2. 为什么持续这么久没有重规划，如果 10 来分钟，不应该是跳点处理吗？

问题:
1. 41 号点为什么会头两次失败呢

问题:
1. "只把局部阻塞点附近 0.75m 范围内的障碍点云（见 src/planner/planner_completion.cpp:119-122）注入全局代价地图"带来的问题是什么
2. path_empty 就会导致重规划的进程中断吗，我记得别的问题(例如: 局部感知暂时没收到)也会 path_empty
3. "晃荡位移会反复清零 20s 确认计时和 60s 等待上限" 我记得之前实现过重规划开启后就不会判定"晃荡位移需要跳点"，是这样吗？


## out of bound


## 全局重规划失败的解决方案
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. FHZN-C 上有任务调度等模块；X30-C 上有导航栈等
4. 我实测全局重规划功能，出现问题，总结在 @/home/jazzy/Workspace/agy_plan/20261130_replan_and_blockage_analysis.md
- FHZN-C: ssh cat@121.41.75.74 -p 20011(密码: cat)
- X30-C: ssh cat@192.168.2.99(密码: cat，需要经过 FHZN-C 跳转)
请分析文档里的方案是否可行，具有工程落地能力？简要说明。

你先实现
```
• 增加“沿参考路径长期无净前进进展 + 观测到受阻”的重规划触发判定：不再强依赖 <= 0.3m 的窄窗口 OSCILLATION，只要持续一段时间（如
 10~15s）未沿路径向目标推进且期间前方受阻，就能触发全局重规划。
• 对单帧 blocked == false 增加消抖：不再因车体晃荡转向时单帧未检测到障碍就立刻清零 confirm_since，而是连续畅通超过阈值或真正取得向目标的净进展才重置。
```
将相关模块拉取 dev 最新，并在 dev 上切出 dev-global-replan 分支(大部分模块 origin 已经有该分支了，有了的话你需要先合并 dev 分支)

请实现
```
从 obstacle.position（或 obstacle.points）出发，在 plannerCloudCrop 的不可通行障碍点（intensity <
obstacleTraversityThre）中做局部连通域聚类扩展，替代硬编码的 0.75m 半径截断：

1. 连通扩展：以邻域间距阈值（如 0.3m ~ 0.4m，略大于体素/栅格分辨率）做
BFS/区域生长，把与当前阻塞点物理连通的整片障碍物（如整扇关着的门、整排围栏）完整纳入 globalBlockageCloud。
2. 安全上限：限制最大扩展半径（如 2.5m ~ 3.0m），防止极端情况下沿着墙体无限蔓延把整张走廊地图都封死。
3. 效果：既能一次把整扇门/宽障碍在全局代价地图里封住，避免重规划贴边绕行 2 秒又撞上；又不会把不连通的远端零散噪点误写入代价地图。
```
将相关模块拉取 dev 最新，并在 dev 上切出 dev-global-replan 分支(大部分模块 origin 已经有该分支了，有了的话你需要先合并 dev 分支)

请实现
```
将 120s 无进展超时的刷新条件从“相对上一点移动 >= 0.25m”改为“朝目标有效推进才刷新”：
1. 维护历史最小剩余距离 best_distance_remaining：
    • 在 WaypointNavigationAttempt 中记录本次导航到达过的最小 distance_remaining。
    • 仅当新收到的 feedback->distance_remaining 比历史最佳值实质缩短（例如 best_distance_remaining - distance_remaining >= 0.25f）时，才更新
    best_distance_remaining 并刷新 attempt->deadline（120s）。
    • 门前晃荡（往返移动、横向摆动）虽然每次相对位移 >= 0.25m，但无法持续压低 best_distance_remaining，因此不会刷新 120s deadline。
2. 终点对准与无剩余距离场景的兼容：
    • 当已经进入终点附近（如 distance_remaining <= 0.5f）做最终朝向对齐时，保留 pose_progress() 的角度变化判定；
    • 在尚未收到有效 distance_remaining（或无剩余距离反馈的导航模式）时，才回退使用原里程计位移判定。
3. 效果：
    • 只要机器狗在门前晃荡超过 120s 且没有实质更接近目标点，poll_waypoint_navigation() 就会触发超时取消，正常进入 max_retry 重试和
    failure_handling: skip 跳点兜底。
```
将相关模块拉取 dev 最新，并在 dev 上切出 dev-global-replan 分支(大部分模块 origin 已经有该分支了，有了的话你需要先合并 dev 分支)

## inspection checkout 逻辑
bringup 可以切换管理模块的 dev 或主分支，我想新增功能，说明:
1. 因为一些开发测试的需要，我会在几个模块专门针对某一功能的专有分支，例如: dev-global-replan；但我会在开发机上完成，才推送到端侧上
2. 我希望 bringup 支持这个 checkout，但注意只有远程 origin 存在时，才拉取并切换
3. 端侧上一些模块会残留绑定远程过期分支，我希望能够删除，不影响 update
请分析需求，并简要说明方案。


请完成
```
在 src/planner/planner_guards.cpp:41-58 中，当前只要出现 1 帧 !odometryIsFresh(now) || !navigationInputsFresh(now)，就会立刻调用
globalBlockage.reset() 把已累计的 20s 确认计时和 60s 上限清零。

解决方案（简述）

把 "单帧断流立刻 reset()" 改为 "短时断流暂停/顺延计时，超时再 reset()"：

1. 增加断流容忍窗口（如 kInputOutageResetSeconds = 1.0s ~ 2.0s）：
    • 感知/定位刚出现超时时，不立刻调用 globalBlockage.reset()，而是记录断流开始时刻 outage_since_（例如通过 globalBlockage.
    noteInputOutage(now)）。
2. 短时抖动恢复后顺延计时（不白送也不清零）：
    • 如果在 1.0s ~ 2.0s 内输入恢复新鲜，将 confirm_since、wait_since 和 last_progress_ 向后顺延本次断流时长（这样断流期间不会计入 20s
    堵塞时间，同时保留恢复前已累计的进度）。
3. 持续断流则彻底重置：
    • 若断流持续超过 1.0s ~ 2.0s（确认为真正的定位/感知丢失而非瞬时掉帧），再执行 globalBlockage.reset()，防止定位恢复跳变后误触发重规划。
```

## 停障功能错误
local_planner 暂存区里的内容是我之前希望解决停障模式的问题(遇到能正常通过的通道也无法通过)，但实机测试发现完全不行，还是会直接卡住(在通道里)。请分析合适的停障模式是怎么样的，并简要说明你的方案。

按照以下方案实现 local_planner 的停障模式，并注意先使 dev-obstacle-stop 合并 dev 的最新 origin 提交(不要产生新提交，不要管远程 origin 的 dev-obstacle-stop，我到时会手动 git push --force)，你再实现
```
二、合适的停障模式应该是什么样的
停障模式（OBSTACLE_STOP）的核心语义应当是：“通道内允许小幅微调/居中通过，前方真正堵死时才原地安全停住，绝不大幅绕行或换道”，而不是“只允许死走一
条线，擦边就锁死”：

1.
保留受限走廊内的局部微调能力：允许局部规划器在全局参考线附近一个受限的横向偏移与航向偏差范围内，选择无碰撞的局部路径（自动实现通道居中、避开侧壁
擦碰和全局路径离散误差），但禁止大角度偏离参考线去寻找别的绕行通道。
2. 明确区分“侧向擦碰/入口未对正”与“前方真正堵死”：
    • 只要受限走廊内还存在可行路径，就不应触发停障；
    • 只有当受限走廊内所有可通行微调路径都被堵死时，才判定为前方阻挡，进入停障状态机。
3. 停障距离与恢复逻辑稳定：
    • 触发停障后，按前方有效阻挡距离平滑减速并停在安全间距前；
    • HOLDING 状态下持续评估受限走廊是否重新通畅，确认清除后恢复通行，超时则上报上层中止。

──────
三、简要方案

基于当前 local_planner 的架构，可以按以下思路调整 OBSTACLE_STOP 模式：

1. 在“受限走廊”内恢复局部候选路径筛选（替代一刀切跳过搜索）
    • 在 OBSTACLE_STOP 模式下，仍然保留 36 × groupNum 候选路径（或可缩尺的局部候选）的碰撞与评分流程，但增加停障走廊约束：
        • 候选路径末端/沿途相对 latest_global_path_（或目标方向）的横向偏离不超过允许的微调阈值（例如 stopMaxLateralOffset），方向偏差不超过
        stopMaxDetourAngle；
        • 在评分中对贴近全局参考线的路径给予更高权重，实现“优先走参考线，参考线偏了/擦边时自动往通道中心让一点”。
    • 这样可通行通道里即便全局路径略有偏心、车身略有航向角，也能选出无碰撞的局部路径顺利通过，且不会像 OBSTACLE_AVOID 那样大幅绕路。
2. 仅在“受限走廊内无任何可行路径”时触发停障状态机
    • 若受限走廊内能选出可行路径：视为未阻塞，正常走 CLEAR（若此前处于停障中，则按 obstacleStopClearTime 去抖恢复）并发布选中的局部路径。
    • 若受限走廊内找不到任何可行路径（包含缩尺搜索后仍无解，说明通道前方确实堵死）：此时进入停障状态机（CONFIRMING -> APPROACHING ->
    HOLDING），沿名义参考路径/最后可行方向计算有效前向停障距离并裁剪路径。
3. 修复 arc = 0 秒锁死与过宽包络问题
    • 在计算停障距离 stopTravel 时，避免将起点 (0, 0) 的原地旋转扫掠和车体后半段侧向点直接映射成 arc =
    0（应当只对前向推进过程中真正阻挡车体通过的障碍计算前向碰撞弧长，若车体侧方在通道内已贴墙但需要小幅转向对准，应由受限走廊内的微调/原地对准处
    理，而不是直接锁死 HOLDING）。
    • 适当评估并收紧 evaluateStopReference 中的膨胀 margin（当前双侧额外膨胀近 0.38
    m），使其与实际车身宽度及点云分辨率匹配，避免正常通道在几何上就被判定为不可过。
```

这是 gemini 给的补充建议，请分析是否符合你的想法
```
针对上面提到的 3 个边界问题，补充方案可以做得很轻量，主要改在 include/stop_reference.hpp 和 src/planner/planner_obstacles.cpp：

1. 拐角法向平滑：避免折线弯道误杀非零 offset 候选

• 做法：在 corridorPath() 计算 normalYaw 时，不再只用相邻 1 个步长（i - 1 到 i + 1），而是取前后一定弧长窗口（例如前后各 0.2 m
内的参考点）计算平滑切向；同时只对额外横向偏移本身产生的偏角和超限做限制（例如检查 |offset| <= lateralLimit
与平移步长合理性），避免参考线折角处因 offset * ΔnormalYaw 在 0.025 m 单步内跳变而触发 headingError > headingLimit 被全盘拒绝。

2. 消除“偏离超限”和“全员 entryBlocked”时的静默死锁

• 放开初始偏离的回线限制：在 corridorPath() 中去掉 std::hypot(start.x, start.y) > lateralLimit 直接返回 {} 的硬截断，改为用 lateralLimit
仅约束相对参考线的额外居中偏移（std::abs(offset) <= lateralLimit），确保车体哪怕临时偏出参考线 0.25 m
以上，仍能先平滑回到通道内，而不是直接断路发空路径。
• 兜底更新停障状态机：在 evaluateStopReference() 末尾，如果所有候选都因 entryBlocked 或异常原因导致 cycle.stopCandidatePath.empty()，不再直接
return 跳过状态机，而是显式按阻塞更新 updateObstacleStopState(cycle.now, true, 0.0, 0.0)，保证在真被卡死时能正常走 CONFIRMING -> HOLDING ->
abort 上报流程，不会无声卡死。

3. 将碰撞附加余量参数化/适度收紧

• 做法：将 evaluateStopReference() 中硬编码的 margin = std::sqrt(2.0) * terrainVoxelSize + 0.05 中的附加余量（0.
05）抽成参数（或根据实机定位精度默认收紧至 0.02 m），在保证体素误差安全的前提下，为 0.8 m 级极窄通道多留出 ~6 cm 的双侧通行空间。
```

问题: 
1. 当前导航栈(~/Workspace/ 下)里的全局重规划(局部持续阻塞后触发)是如何在栅格地图里划出阻塞(阻塞的样式如何)的，请简要并举例说明

## inspection_bringup 不同楼层

## 新的全局重规划
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. D1M-A 上有同样的模块部署
4. 局部持续堵塞后的全局重规划功能: global_blockage_replan: true 
5. D1M-A 最近一次任务下发，我故意测试全局重规划功能，出现以下问题:
- 至少有一次全局重规划失败
- 有一次我人为阻塞路径后，狗出现撞人的情况
请分析，并简要说明
- D1M-A: ssh cat@172.1.6.7(密码: cat)

~/Workspace/algos_ws/ 下是我的导航栈，这是我实测后 gemini 提供的建议和方案，请分析其合理性，并简要说明
```
一、解决全局重规划失败

1. 打破 TerrainObstacleLayer 与 EventDrivenPlanner 的死锁：
    • 在 src/terrain_obstacle_layer.cpp:639-644 中，当 corroborateBlockage 返回 0 confirmed points 或无法生成有效阻塞线时，不再静默
    return，而是向 src/event_replanning.cpp:157 反馈该 stamp 的拒绝/确认状态，使其及时退出等待并恢复规划（或明确失败），避免白等 17
    秒直至租约超时。
    • 放宽 TerrainObstacleLayer 对局部阻塞点云的复核条件（当前硬编码 0.75 s 内 3 帧、半径 0.1 m 投票，人轻微移动即归零），或直接以 localPlanner
    持续确认 20 秒后的聚类结果为准。
2. 调整重规划配额策略：
    • 适当调大 event_replan_max_replans（当前仅 2
    次），并在单段内若前一次阻塞已通过绕行恢复前进（progress），允许重置或放宽配额，避免多次受阻直接报 NO_VALID_PATH (208) 中止。


二、解决人为阻塞路径后狗撞人

1. 在 OBSTACLE_AVOID 模式下增加近距安全气泡急停：
    • 在 localPlanner（或 cmd_vel_guard）中增加与车速挂钩的前向最小安全距离检查：一旦车体前方包络 + 制动余量内（如 < 0.6
    m）出现障碍点，直接刹停（发布空路径/零速），禁止继续在近距离发布绕行路径（当前日志显示 0.32–0.64 m 仍在绕行）。
2. 修正缩尺碰撞检测走廊窄于车宽的问题：
    • 修复 ~/Workspace/algor_ws/src/local_planner/src/planner/planner_collision.cpp:71-74 中 pathScale 缩小时近端检测宽度被同步压缩到小于实际
    vehicleWidth (0.47 m) 的问题，确保碰撞检测横向包络始终覆盖真实机身加安全裕度；同时降低近距离路径的障碍点容忍阈值 pointPerPathThre（当前为
    4）。
```

## 停障功能有问题
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. D1M-A 上有同样的模块部署
4. local_planner 有两种避障模式切换(绕障、停障模式)
5. D1M-A 最近一次任务下发，我测试停障模式，出现以下情况:
- 狗能正常从通道经过(符合期望)，但是我人为阻塞路径后，狗并没有停障，而是使用横向速度绕障，并且挨的和人很近，出现踩脚的情况
请分析，并简要说明
- D1M-A: ssh cat@172.1.6.7(密码: cat)

## bringup 写入默认导航配置
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. 将有 dev-global-replan 分支的模块的 dev 分支和 origin 同步；同步完成后，将 dev-global-replan 合并进 dev；合并完成后，推送 origin
4. 注意: 尽量不要产生新提交(如果必要可以接受)


这些配置写入 bringup 的默认导航配置里
```
terrain_obstacle_layer:
    confirmation_votes: 2  # 近5帧内至少2帧确认即入图，减少人员微动导致的拒收
    confirmation_radius_scale: 2.0  # 投票匹配半径缩放（0.1m * 2.0 = 0.2m）

event_replan_max_replans: 3 
```

## inspection_bringup out of bound 问题
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. 当端侧定位发散时，平台下发导航任务，当前会自动进行重定位
4. 但现在有一种情况:
- 一个多层地图场景
- 狗定位没有发散，但狗导航道 2 楼时，遥控器介入，操控狗到 1 楼；导致导航模块没有记录栅格地图的切换
- 这时如果下发导航任务，狗不会重定位，但实际无法导航
请分析，并简要说明解决方案

## 请查看 X30-C 上的全局规划器
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. FHZN-C 上有任务调度等模块；X30-C 上有导航栈等
4. 请查看 X30-C 当前运行的是什么全局规划器
- FHZN-C: ssh cat@121.41.75.74 -p 20011(密码: cat)
- X30-C: ssh cat@192.168.2.99(密码: cat，需要经过 FHZN-C 跳转)
请分析，并简要、简短说明


## X30-C 254
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. FHZN-C 上有任务调度等模块；X30-C 上有导航栈等
4. X30-C 刚才运行导航任务出现以下 WARN; 另外这条 WARN 出现了几次
```
12月 01 13:55:22 lubancat run_navigation.sh[40183]: [navigation_supervisor-1] [planner_server-4] [1796104522.533110513] [WARN] [planner_server]: GridBased: keeping original Smac path (146 poses); straightening not applied: Neither straightened nor original Smac path passes swept-footprint validation: segment 76: footprint overlaps blocked cell (760,1526) cost=254 at pose (49.907010,-9.033334) yaw=2.204029
```
- FHZN-C: ssh cat@121.41.75.74 -p 20011(密码: cat)
- X30-C: ssh cat@192.168.2.99(密码: cat，需要经过 FHZN-C 跳转)
请分析，并简要说明


## smac_straight
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. 局部持续堵塞后的全局重规划功能: global_blockage_replan: true 
4. 我现在想 global_blockage_replan 成功后，保存一份添加全局阻塞的快照在 /tmp 下
请分析合理性，并简要说明

1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. 局部持续堵塞后的全局重规划功能: global_blockage_replan: true 
4. 我现在想 global_blockage_replan 成功后，保存一份添加全局阻塞的快照在 /tmp 下
5. 这是 gemini 建议的方案，请分析合理性。并简要说明。
```
建议采用“旁路异步监听 + 环形限量落盘”的执行方案，尽量不侵入实时规划链路。简要方案如下：

1. 架构选择：旁路独立监听（推荐）

无需在 ~/Workspace/algor_ws/src/multi_map_nav_ros2/src/event_replanning.cpp:224-233 的 BT tick() 或
~/Workspace/algor_ws/src/multi_map_nav_ros2/src/terrain_obstacle_layer.cpp:710-720 的 updateCosts() 持锁路径中做任何文件
I/O，而是利用现有已发布的话题做旁路触发：

• 触发信号：监听 EventDrivenPlanner 发布的状态（见 ~/Workspace/algor_ws/src/multi_map_nav_ros2/src/event_replanning.cpp:435-462），当状态为
tracking 且 blockage_stamp_ns 首次变为更大的非零值时，判定为一次 global_blockage_replan 成功（同一 blockage_stamp_ns 去重，只存一次）。
• 数据采集：缓存最新的 /global_costmap/costmap（含静态层 + 阻塞线 + 膨胀层）、重规划输出路径及当前机器人位姿。

(备选：若必须内置在 multi_map_nav_ros2 中，也只在 required_terrain_stamp_ > 0 且 ComputePathToPose
成功时向后台独立线程投递内存副本，由后台线程异步写盘。)
──────
2. 快照内容与存储格式

在 /tmp/blockage_snapshots/<时间>_task<id>_seg<id>/ 下保存轻量文件：

1. costmap.png（或 .pgm）：压缩后的全局代价地图（可叠加绘制机器人位置、阻塞时刻路径），比未压缩二进制节省 10 倍以上空间。
2. meta.json / meta.yaml：记录地图
resolution、origin、blockage_stamp_ns、task_id、segment_id、revision、机器人位姿及路径点列，方便后续脚本叠加分析。
──────
3. 端侧安全与资源保护

• 默认关闭，按需开启：通过配置参数（如 save_blockage_snapshot: false）控制，仅现场排障/测试时开启。
• 环形淘汰防撑爆 /tmp：每次写入前检查目录数量或总大小（例如最多保留最近 10~20 份 或不超过 50 MB），超出则自动删除最旧的快照目录，避免耗尽端侧
tmpfs 内存。
• 低优先级异步写盘：图像编码与写盘在独立低优先级线程/进程中完成，确保不影响端侧导航控制周期。
──────
4. 验证步骤

1. 离线/仿真验证：验证去重逻辑（同一阻塞不重复存）、环形清理（超出上限自动删旧）、以及 periodic 模式下普通周期重规划不会误触发。
2. 端侧实测：打开 global_blockage_replan: true 与快照开关，人工遮挡触发一次绕行后，检查 /tmp/blockage_snapshots/ 下的图片与 meta
是否准确反映阻塞位置与新路径，同时确认规划耗时与 CPU/内存无明显波动。
```

## X30-C 254
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. FHZN-C 上有任务调度等模块；X30-C 上有导航栈等
4. X30-C 刚才运行导航任务卡在道路中间不动(当前)
- FHZN-C: ssh cat@121.41.75.74 -p 20011(密码: cat)
- X30-C: ssh cat@192.168.2.99(密码: cat，需要经过 FHZN-C 跳转)
请分析，并简要说明

这个问题是哪个模块的哪个 commit 导致的
```
500 Internal Server Error: [{"error": "HTTP 409: 已有检查正在进行，请等待完成。"}]（首次超时的算法检查仍在后台/算法端运行中，导致重试请求触发 409 冲突）。
```

## 409 超时
1. ~/Workspace 下是任务调度、平台交互相关模块；导航栈；驱动相关模块
2. 你现在在开发机，实际模块跑在端侧
3. 实际运行，端侧出现
```
500 Internal Server Error: [{"error": "HTTP 409: 已有检查正在进行，请等待完成。"}]（首次超时的算法检查仍在后台/算法端运行中，导致重试请求触发 409 冲突）。
```
```
算法/平台侧任务超时与重入问题：Task 1302 在 task_hub_node 侧超时（约 71s），但服务端检查未结束，导致重试触发 HTTP 409。最终任务被取消
```
4. 以下是 gemini 给出的方案，请分析其合理性。并简要说明
```
围绕“不触发 409 冲突”和“单点失败不拖垮整条路线”，解决方案分两层：

1. 避免超时重试引发 HTTP 409 冲突（inspection_task_hub）

• 超时交由运行层统一清理后再回调（与 ~/Workspace/task_ws/src/inspection_task_hub/src/task_scheduler/core/task_coordinator.cpp:999-1001 中
is_single_point_detection 的处理对齐）：
    • 在 execute_current_task() 中豁免单点 call_algorithm 的 coordinator 硬超时，由算法执行链路（algorithm_mqtt.cpp +
    algorithm_mqtt_bridge_node）负责超时控制与 stop 清理；确认旧会话已终止后再通过 on_algorithm_task_result() 触发重试或结束。
    • 若需保留 coordinator 兜底超时，则在超时分支必须先发送 stop_algorithm_request 并等待停止确认，再允许 retry 或推进到下一个任务；且在
    on_algorithm_session_event() 中严格校验当前活跃
    request_id，忽略已过期会话的延迟回调，避免出现“旧任务还在跑，新任务/下一航点导航已下发”的并发错乱。


2. 单点检测失败不影响整条巡检任务（容错策略）

• 将单点检测/算法任务的失败策略默认设为 SKIP：
    • 在 ~/Workspace/task_ws/src/inspection_task_hub/src/task_scheduler/core/task_coordinator.cpp:1876-1882 中，只有 failure_handling ==
    TaskFailureHandlingEnum::SKIP 时才会在重试耗尽后记录失败事件并调用 move_to_next_task() 继续巡检，否则会走 navigate_to_safety_point()
    甚至导致整条路线失败。
    • 因此应在路线配置/任务解析默认值中（~/Workspace/task_ws/src/inspection_task_hub/src/task_scheduler/core/route_manager.cpp:966-968
    及平台下发 YAML 生成处），将 call_algorithm（及单点 *_alarm 检测任务）的默认 failure_handling 设为 skip（除非用户显式要求失败返航/中止）。
    • 这样单个航点的算法或检测异常只会标记该子任务失败并上报平台，机器人继续完成后续航点与巡检任务。
```
