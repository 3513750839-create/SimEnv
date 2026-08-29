# competition_navigation

当前导航系统使用 SCAN 三维局部规划：

```text
SCAN-Planner -> /scan/cmd_vel -> safety relay -> /cmd_vel
             -> junior_ctrl/RL -> A1
```

SCAN 是独立三维局部规划器，不消费二维局部代价地图。

## 默认启动

```bash
source devel/setup.bash
./auto.sh
```

等机器人站稳、Fast-LIO 和地图初始化完成后，系统启动：

- `/competition_navigation/scan/cloud`：与真值位姿同步的 odom 点云；
- `/grid_map/occupancy`：SCAN 三维局部占据地图；
- `/scan_planner_node/optimal_list`：SCAN 优化局部轨迹；
- `/scan/cmd_vel`：SCAN 原始速度；
- `/cmd_vel`：经过 SCAN 专用安全限幅和超时保护后送给 RL 的速度。

RViz 使用“2D Nav Goal”发送目标。当前楼层由
`/competition_slam/current_floor` 决定。

## 运行模式

```bash
# 默认：SCAN 直接目标导航
./auto.sh

# SCAN 只规划和显示，不把速度送给 A1
SCAN_SHADOW_MODE=true ./auto.sh
```

只有 `scan_cmd_vel_relay` 可以把 SCAN 速度转发到 `/cmd_vel`。

## A1 适配约束

- SCAN 输入为 `/competition_slam/fastlio/self_filtered_cloud`，点云已经在
  `odom` 坐标系。
- `scan_sensor_adapter_node` 将点云与真值里程计在 50 ms 内配对，并通过
  TF 读取 `base -> laser_livox` 外参；SCAN GridMap 内部再次按时间戳同步
  点云和射线原点。
- A1 水平碰撞体采用半径 `0.17 m`、中心前后偏移 `+/-0.15 m` 的双圆模型。
- 闭环控制以 `vx` 和 `wz` 为主，并将 `max_vy` 限制为 `0.08 m/s`，仅用于
  消除横向轨迹误差，避免过大的侧移指令造成左右振荡。

上游 SCAN 核心源码位于 `src/scan_planner_vendor`，Go2 模型、Go2 步态、
运动学仿真和传感器仿真均未接入。
