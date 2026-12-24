## 删除过期远程分支
```bash
git config --get-all remote.origin.fetch

git config --unset-all remote.origin.fetch \
  'refs/heads/feasible_261109:refs/remotes/origin/feasible_261109'

git fetch origin --prune

git pull
```


## 拉取远程新分支
```bash
export http_proxy=http://127.0.0.1:17897
export https_proxy=http://127.0.0.1:17897

cd ~/Workspace/algor_ws/src

do
  git remote set-branches --add origin dev-global-replan git remote set-branches --add origin dev-global-replan
  git fetch origin
  git switch --track origin/dev-global-replan
  git status --short --branch
  git log -1 --oneline
done
```

## codex 下载慢
```bash
npm config set registry https://registry.npmmirror.com
codex
```

## 数据集录制
```bash
RUN="$HOME/bags/global_replan_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"

ros2 param dump /multi_map_nav_node > "$RUN/multi_map_nav.yaml"
ros2 param dump /global_costmap/global_costmap > "$RUN/global_costmap.yaml"

ros2 bag record -s sqlite3 \
  --max-cache-size 134217728 \
  -o "$RUN/bag" \
  /plan /local_goal /local_goal_body \
  /local_path /local_planner/direction_debug \
  /path_follower/debug /path_follower/speed_debug \
  /local_planner/clear_path_preview \
  /local_planner/turn_path_preview \
  /cmd_vel_nav /cmd_vel /robot_control_server/move/cmd_vel \
  /odometry_horizon /odometry_multi_maps \
  /odom/mc_odom /leg_odom /imu/data \
  /terrain_map /planner_cloud_crop \
  /map /global_costmap/costmap /global_costmap/costmap_updates \
  /localization_health /localization_reset \
  /robot_gait_state /navigation/speed_limit_state \
  /navigation/obstacle_policy_state \
  /local_planner/navigation_state /local_planner/goal_state \
  /local_planner/obstacle_event /cmd_vel_guard/diagnostics \
  /rosout \
  /tf /tf_static \
  /local_planner/global_blockage /local_planner/replan_request \
  /global_costmap/terrain_observation \
  /multi_map_nav/event_path_lease /multi_map_nav/event_plan \
  /task_hub/navigation_results \
  /compute_path_to_pose/_action/status \
  /navigate_to_pose/_action/status \
  /multi_map_navigate_to_pose/_action/status
```

全局重规划的数据录制
```bash
ros2 bag record -s sqlite3 \
  --max-cache-size 134217728 \
  -o "$RUN/bag" \
    /tf /tf_static /map \
    /odometry_horizon /terrain_map /planner_cloud_crop \
    /global_costmap/costmap \
    /global_costmap/terrain_obstacle_layer \
    /global_costmap/terrain_obstacle_layer_updates \
    /global_costmap/published_footprint \
    /global_costmap/terrain_observation \
    /local_planner/global_blockage \
    /local_planner/replan_request \
    /multi_map_nav/event_path_lease \
    /multi_map_nav/event_plan \
    /plan /local_path /local_goal /local_goal_body \
    /local_planner/direction_debug \
    /local_planner/navigation_state \
    /local_planner/goal_state \
    /local_planner/obstacle_event \
    /path_follower/debug /path_follower/speed_debug \
    /cmd_vel_nav /cmd_vel \
    /cmd_vel_guard/status /cmd_vel_guard/diagnostics \
    /localization_health /localization_reset \
    /robot_basic_state /robot_gait_state /robot_fault \
    /navigate_to_pose/_action/status \
    /compute_path_to_pose/_action/status \
    /follow_path/_action/status \
    /event_log /rosout
```

## 查看全局规划器

```bash
ros2 param get /planner_server planner_plugins
ros2 param get /planner_server GridBased.plugin
ros2 lifecycle get /planner_server
```

应分别看到：

```bash
String values are: ['GridBased']
String value is: smac_straight_planner::SmacStraightPlanner
active [3]
```

## 查看局部规划路径
```bash
RUN="$HOME/bags/global_replan_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"

ros2 bag record -s sqlite3 \
  --max-cache-size 134217728 \
  -o "$RUN/bag" \
  /odometry_horizon \
  /terrain_map \
  /plan \
  /localization_health \
  /robot_gait_state \
  /local_path \
  /free_paths \
  /local_planner/turn_path_preview \
  /local_planner/clear_path_preview \
  /local_planner/navigation_state \
  /local_planner/goal_state \
  /local_planner/direction_debug \
  /path_follower/speed_debug \
  /cmd_vel_nav \
  /cmd_vel \
  /cmd_vel_guard/status
```

```
ros2 bag record -s sqlite3 \
  --max-cache-size 134217728 \
  -o "$RUN/bag" \
  /odometry_horizon \
  /terrain_map \
  /plan \
  /localization_health \
  /robot_gait_state \
  /local_path \
  /free_paths \
  /local_planner/turn_path_preview \
  /local_planner/clear_path_preview \
  /local_planner/navigation_state \
  /local_planner/goal_state \
  /local_planner/direction_debug \
  /path_follower/speed_debug \
  /cmd_vel_nav \
  /cmd_vel \
  /cmd_vel_guard/status
```

##  intent_mpc 点云数据集
```bash
# 将 <SCENARIO_NAME> 替换为场景名，如 s1_head_on / s2_crossing / s5_static_turn
# 1. s1_head_on（迎面逼近，~25 s）：行人从机器人正前方 56 m 正常步速直走过来，到 1.01.2 m 停下并离开（重复 2 次）。
# 2. s2_crossing（单人横穿，~25 s）：行人从左到右、再从右到左横穿机器人前方 1.5~3.0 m 区域（重复 2 次）。
# 3. s3_multi_crowd（多人交叉/狭道，~30 s）：23 人在机器人前方 1.54.5 m 同时交叉走动或迎面经过。
# 4. s4_parallel_safe（侧方安全通过 — 负样本，~25 s）：行人在机器人左侧或右侧 1.8~2.5 m 平行走过，不进入正前方走廊（验证不误停）。
#5. s5_pure_static（无人静止基线 — 负样本，~20 s）：视野内无任何移动物体（验证静态点云 0 误报）。

ros2 bag record -o $HOME/bags/s7_ego_moving_with_person_on_$(date +%Y%m%d_%H%M%S) \
  /lidar/airy \
  /odometry_horizon \
  /local_path \
  /terrain_map \
  /tf \
  /tf_static
```

### 实机测试 intent
```bash
ros2 bag record -o ~/bags/intent_test_$(date +%Y%m%d_%H%M%S) \
  /lidar/airy \
  /odometry_horizon \
  /local_path \
  /tf \
  /tf_static \
  /intent_safety_guard/stop_request \
  /intent_safety_guard/status \
  /intent_safety_guard/markers
```

更新点云消息名称后
```bash
mkdir -p ~/bags
ros2 bag record -o ~/bags/d1m_horizon1_$(date +%m%d_%H%M%S) \
  /cloud_registered_body_horizon \
  /odometry_horizon \
  /local_path \
  /intent_safety_guard/status \
  /intent_safety_guard/stop_request \
  /intent_safety_guard/markers \
  /cmd_vel \
  /cmd_vel_nav \
  /tf \
  /tf_static
```


## 实机测试 mppi
```bash
ros2 bag record -o ~/bags/mppi_d1m_$(date +%m%d_%H%M) \
   /odometry_horizon /plan /terrain_map /localization_health /robot_gait_state \
   /intent_safety_guard/stop_request \
   /local_path /optimal_trajectory /local_costmap/costmap \
   /local_planner/navigation_state /local_planner/goal_state \
   /local_planner/motion_block_state /local_planner/replan_request \
   /local_planner/turn_path_preview /local_planner/clear_path_preview \
   /cmd_vel_nav /cmd_vel
```

### 实机测试 bspline
```bash
ros2 bag record -o ~/bags/elastic_$(date +%Y%m%d_%H%M%S) \
  --topics \
  /odometry_horizon \
  /terrain_map \
  /plan \
  /multi_map_nav/event_plan \
  /multi_map_nav/event_path_lease \
  /localization_health \
  /localization_reset \
  /robot_gait_state \
  /local_path \
  /local_planner/turn_path_preview \
  /local_goal \
  /local_goal_body \
  /local_planner/goal_state \
  /local_planner/navigation_state \
  /local_planner/motion_block_state \
  /local_planner/replan_request \
  /local_planner/global_blockage \
  /navigation/obstacle_policy_state \
  /cmd_vel_nav \
  /cmd_vel \
  /cmd_vel_guard/status \
	/cmd_vel_guard/diagnostics
```
