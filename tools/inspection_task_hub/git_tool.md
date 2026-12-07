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
