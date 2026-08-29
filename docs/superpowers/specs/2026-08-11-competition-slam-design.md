# competition_slam 设计方案

## 目标

为比赛仿真建立在线、单楼层的二维建图系统。Fast-LIO 负责激光雷达与 IMU 融合、三维点云去畸变和局部里程计；Cartographer 2D 使用水平激光切片与 Fast-LIO 里程计生成分辨率为 0.05 米的二维栅格地图和全局地图修正。控制器始终只使用 Fast-LIO 的局部里程计。

## 本期范围

- 新建 `competition_slam` Catkin 功能包。
- 在 `src/` 中引入 Fast-LIO、Cartographer ROS 官方源码，并在依赖检查后安装必要系统依赖。
- 使用 `/livox/lidar2` 与 `/livox/imu` 作为雷达与 IMU 输入。
- 整条 SLAM 数据链统一采用 0.1 米最小有效距离。
- 实时发布 `/map`，并提供手动保存接口，输出 PGM 和 YAML 格式地图。
- 默认由 `auto.sh` 启动建图；`ENABLE_SLAM=0 ./auto.sh` 可禁用建图。

## 本期不做的内容

- 不实现多楼层状态机或子图调度。
- 不重写 Fast-LIO、Cartographer 或点云处理为 GPU/CUDA 版本。
- 不将 Cartographer 位姿反馈给机器人控制器。
- 不使用 Gazebo 真值里程计作为 SLAM 输入。

## 坐标系职责

Fast-LIO 负责持续、局部连续的坐标变换：

```text
odom -> base_link
```

Cartographer 负责全局地图修正和栅格地图：

```text
map -> odom
map
```

机器人全局位姿为 `map -> odom -> base_link` 的组合。控制器和 RL 只使用 Fast-LIO 的局部 `odom` 位姿，因此 Cartographer 回环修正不会造成控制坐标系跳变。

## 数据流

```text
/livox/lidar2（unitree_guide/CustomMsg）--+--> Livox 消息桥接 --> Fast-LIO
/livox/imu --------------------------------+
                                                     |
                                                     +--> Fast-LIO 里程计 / TF（odom -> base_link）
                                                     +--> 去畸变后的配准点云
                                                               |
                                                               v
                                                    水平切片 --> /competition_slam/scan_2d
                                                               |
Fast-LIO 里程计 ----------------------------------------------> Cartographer 2D
                                                               |
                                                               +--> /map 和 map -> odom
```

`competition_slam` 负责消息桥接、水平切片、地图保存接口、启动文件和命名空间/重映射配置；不修改 Fast-LIO 或 Cartographer 的上游算法实现。

## 传感器与时间规则

- Fast-LIO 雷达输入：`/livox/lidar2`。
- Fast-LIO IMU 输入：`/livox/imu`，保持当前仿真的 200 Hz。
- 消息桥接必须保留扫描消息头、时间基准、点内时间、雷达坐标系和点顺序。
- 雷达传感器和所有后续过滤器均使用 0.1 米最小距离。现有转换脚本默认的 0.2 米盲区必须修改或覆盖。
- SLAM 使用 ROS 仿真时间 `/clock`，不得引入墙钟时间戳。
- Fast-LIO 输入必须保持在雷达坐标系，不能使用已经由真值里程计变换过的 PointCloud2 数据。

## Cartographer 的职责

Cartographer 以二维模式运行，并启用 Fast-LIO 里程计输入。它接收由 Fast-LIO 去畸变点云生成的二维 LaserScan 风格水平切片。它可以通过扫描匹配和回环优化全局地图，但修正仅作用于 `map -> odom`，不会替代控制器使用的 Fast-LIO `odom -> base_link`。

## 启动与运行方式

`auto.sh` 在 Gazebo、机器人传感器和 ROS 接口就绪后启动建图。启动文件等待必需的雷达、IMU 和 TF 数据到达，不能只以进程启动作为就绪条件。它记录 PID 和日志，使现有清理逻辑能停止本脚本启动的 SLAM 进程。

默认参数：

```text
ENABLE_SLAM=1
地图分辨率=0.05 米
```

手动保存接口将 `map.pgm` 与 `map.yaml` 写入指定输出目录；若目标文件已存在，必须指定新的地图名称，避免无意覆盖。

## 验收标准

1. 安装依赖后，`catkin_make` 能编译新功能包与引入的 SLAM 源码。
2. `./auto.sh` 默认启动仿真和 SLAM；`ENABLE_SLAM=0 ./auto.sh` 不启动 SLAM。
3. Fast-LIO 订阅 Livox 桥接输出与 `/livox/imu`，盲区为 0.1 米。
4. Fast-LIO 持续发布局部里程计；Cartographer 发布 `/map` 和独立的地图修正。
5. Cartographer 接收到有效二维切片，并生成分辨率为 0.05 米的非空栅格地图。
6. 手动保存能生成可读取的 `map.pgm` 和 `map.yaml`。
7. 重启建图系统不会改变控制器行为，也不会让 Gazebo 真值里程计进入 SLAM 数据链。
