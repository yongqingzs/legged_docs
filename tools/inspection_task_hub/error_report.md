| 错误情况 | 具体触发条件 | 例子与处理 |
|---|---|---|
| 定位持续丢失 | 当前路线运行中或暂停时，连续收到新鲜且有效的定位丢失报告至少 2 秒，整条路线失败 | 直接订阅 /localization_health，按 localization/navigation_health 主状态的 mode=3 和定位丢失原因判断，与 MQTT 的 localization_state=unavailable 口径一致。初始化、可用 RTK 接管、重置、消息超时不单独触发；恢复、报告间隔超过 0.5 秒、SLAM 换实例或新路线启动都会重新计时。失败码：LOCALIZATION_LOST |
| 起点被占据，复查仍失败 | 第一次收到 START_OCCUPIED 后，等待 3 秒，重新发起导航；第二次仍返回该错误，整条路线失败 | 狗当前位置无法出发。第一次先等，第二次仍无法出发才终止并上报。参数：navigation_start_occupied_recheck_seconds=3。不是地图上任意位置出现 254 就触发 |
| 导航长时间没有进展，且无法确认停车 | 连续 120 秒没有有效进展，先请求取消；再等最多 20 秒，仍没有导航终态，则整条路线失败；新任务仍可直接下发 | 狗一直卡住，取消后也没有结果；若始终无返回，约 140 秒进入失败处理。参数：navigation_stall_timeout_seconds=120、navigation_cancel_timeout_seconds=20。如果取消后确认停车，仍按原有重试、跳点规则处理，不直接终止路线 |
| 导航目标请求一直没有应答 | 发出目标后 10 秒未得到接受或拒绝应答，进入取消等待阶段；再等 20 秒仍无法确认结束，则路线失败 | 导航服务看起来存在，但请求一直没有结果，约 30 秒后终止并上报。参数：navigation_goal_response_timeout_seconds=10，取消等待仍使用上述 20 秒参数 |
| 底层明确返回停车未确认 | 收到错误码 10001 或 Action 状态 UNKNOWN，本次就进入路线失败，不再等第二次 | 底层已经明确说“旧控制请求未收尾”，任务侧直接终止本次路线并上报，新任务仍可直接下发。导航层单次交接服务等待默认 15 秒：local_handoff_timeout_ms=15000；服务不可用或拒绝时可能提前失败 |
| 返回安全点也失败 | 普通航点先按 max_retry 重试；耗尽后，如果配置为 return_to_safety，返回安全点；安全点导航一旦失败，整条路线失败 | 若 B 点配置 max_retry: 2，则首次尝试加两次重试，共 3 次失败后返回 A；去 A 也失败，就终止并上报。max_retry 默认 0，并没有统一规定“所有错误失败两次就终止” |
| 后台任务停止未确认 | 正常执行中，到需要等待后台任务停止的边界，等待超过该任务 YAML 的 timeout，整条路线失败；默认 30 秒。如果停止明确返回失败，则直接进入失败处理 | 录像配置 timeout: 10，到结束边界要求停止后，10 秒仍未确认，就终止并上报。这个时间来自录像任务自己的 timeout |


路线首次失败时统一请求取消导航和充电执行器、停止后台任务/算法/报警监控，并结束能耗记录和巡检报告；每个 execution_id 只上报一次 task.error。停止请求不等于设备已确认停止。

失败或取消后，可以直接下发新任务，无需重启 task_hub，也无需先调用人工停车确认服务。旧路线的迟到导航结果和定位故障请求不会影响新路线；新路线独立累计定位丢失确认时间。底层仍执行现有导航/充电交接检查，若故障持续，新任务按自己的检查结果失败，不因上一次故障标志永久拒绝接单。

ROS 2 消息（简单对应）：

| 用途 | 话题 | 消息类型与关键字段 |
|---|---|---|
| 定位健康输入 | /localization_health | diagnostic_msgs/msg/DiagnosticArray，查找 name=localization/navigation_health 的状态，读取 values 中的 mode、reason、source_instance、sequence 等字段 |
| 路线失败上报 | /platform/action_events | inspection_interfaces/msg/PlatformEvent，identifier=task.error，output_data 包含 reason_code、reason、execution_id 等字段；inspection_platform_bridge 将其转换为 MQTT task.error |

下面是转换后的 MQTT 消息示例，不是 ROS 2 原始消息：

```json

{
  "tid": "txn_example_001",
  "timestamp": 1795600000000,
  "method": "task.error",
  "name": "巡检失败",
  "type": "error",
  "bid": "平台下发任务时的业务编号",
  "data": {
    "route_name": "route_demo",
    "execution_id": "本次路线执行编号",
    "waypoint_id": 3,
    "reason_code": "NAVIGATION_STOP_UNCONFIRMED",
    "reason": "导航停车未确认",
    "source_event": "navigation_blocked_route",
    "navigation_stop_confirmed": false
  }
}

```

平台主要关注这些字段：

| 字段 | 平台如何使用 |
|---|---|
| bid | 关联平台业务任务；下发时未提供则可能没有此字段 |
| execution_id | 区分同一路线的不同执行批次 |
| reason_code | 区分具体失败类型 |
| reason | 给操作人员显示的失败原因 |
| navigation_stop_confirmed | 为 false 时提示“本次导航停车未确认”；不作为下发新任务的永久限制，新任务仍须通过底层交接检查 |

常见失败码包括：LOCALIZATION_LOST（定位持续丢失）、NAVIGATION_START_OCCUPIED（起点占据复查仍失败）、NAVIGATION_STOP_UNCONFIRMED（停车未确认）、NAVIGATION_TO_SAFETY_FAILED（返回安全点失败）、MULTI_WAYPOINT_STOP_TIMEOUT（后台任务停止确认超时）。定位丢失的 source_event 为 external_route_failure，reason 包含具体定位丢失原因；遇到其他失败码，平台也应展示 reason。

由于 QoS 1 可能重复投递，建议按“设备编号 + execution_id + method”去重。tid 是事件自身的编号，不是原始任务请求的编号。

还有一个协议例外：平台通过 navigation.to.pose 下发的单点导航，仍通过 navigation.to.pose.result 返回失败，data.status="failed"，不会再重复发送 task.error。


## task.status 举例
例如，一条路线要先去 航点 12，到达后执行 云台任务 1003，平台会持续收到同一种 task.status 消息。

下面只展示关键字段。

1. 正在导航到航点 12

{
  "state": "RUNNING",
  "phase": "NAVIGATING",
  "waypoint_id": 12,
  "task_id": 0,
  "message": "正在导航至航点 12"
}

2. 到达后，开始执行云台任务

{
  "state": "RUNNING",
  "phase": "EXECUTING_TASK",
  "waypoint_id": 12,
  "task_id": 1003,
  "task_type": "gimbal",
  "message": "正在执行任务：1003，所属航点 12"
}

如果同时有后台录像，background_tasks 中会列出录像任务，平台可以同时知道“正在导航/操作云台，并且录像仍在运行”。

3. 执行过程中定位丢失

{
  "state": "FAILED",
  "phase": "NONE",
  "waypoint_id": 12,
  "task_id": 1003,
  "reason_code": "LOCALIZATION_LOST",
  "message": "定位丢失，巡检任务已终止"
}

同时保留原有 task.error 事件，里面有更详细的底层错误和停车确认信息。

4. 如果是操作员主动取消

{
  "state": "CANCELLED",
  "reason_code": "OPERATOR_CANCEL",
  "message": "操作员已取消巡检任务"
}

如果所有航点正常执行完，则上报 COMPLETED，进度为 100%，说明为“巡检任务已完成”。
