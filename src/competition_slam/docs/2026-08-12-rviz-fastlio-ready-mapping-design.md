# RViz 自动显示与 Fast-LIO 就绪后建图设计

## 目标

执行 `/home/robot/SimEnv/auto.sh` 后自动打开 RViz。机器人固定站稳且雷达 IMU 稳定后，先启动 Fast-LIO；只有 Fast-LIO 的里程计和注册点云真正稳定输出后，才启动 Cartographer 2D。Cartographer 发布地图后，RViz 自动显示完整建图结果。

本次只修改 `/home/robot/SimEnv/auto.sh` 与 `competition_slam` 功能包，不修改其他功能包，也不进行 Git 操作。

## 启动时序

1. `auto.sh` 启动 Gazebo、A1、传感器和点云转换器。
2. `auto.sh` 启动 RViz，加载 `competition_slam/config/competition_mapping.rviz`。
3. 现有稳定站姿门控继续等待 A1 固定站姿和 Livox IMU 连续稳定。
4. 稳定后启动 SLAM 前端，包括消息桥、Fast-LIO、里程计坐标适配器和水平二维切片。
5. Fast-LIO 就绪门控订阅适配后的里程计和注册点云。
6. 两类消息均连续有效且时间戳向前推进后，门控进程以 `exec` 方式启动 Cartographer 2D。
7. Cartographer 发布 `/map` 和 `map -> odom` 后，RViz 中的二维地图自动显示。

该顺序不使用固定秒数猜测 Fast-LIO 初始化时间，因此 Gazebo RTF 降低或机器负载变化时也不会过早启动 Cartographer。

## Fast-LIO 就绪判定

新增独立门控脚本，只负责判断前端是否可供 Cartographer 使用：

- 订阅 `/competition_slam/fastlio/odometry`。
- 订阅 `/competition_slam/fastlio/cloud_registered_body`。
- 里程计必须包含有限的位置、姿态和有效的非零时间戳。
- 点云必须非空，并带有有效的非零时间戳。
- 两类消息的时间戳必须分别严格递增，旧消息或重复时间戳不计数。
- 默认每类连续收到 3 帧有效消息后才判定就绪。
- 若中途出现无效消息或时间戳倒退，相应连续计数清零。
- 等待过程使用 ROS 仿真时间，不生成或替换任何消息时间戳。
- ROS 关闭时门控正常退出；等待期间定期输出中文状态。

门控成功后使用 `roslaunch competition_slam cartographer_2d.launch` 替换自身进程，保持现有 PID 管理方式简单清晰。

## 启动文件拆分

`mapping.launch` 不再直接同时包含 Fast-LIO 和 Cartographer，而是启动：

- Livox 消息桥；
- Fast-LIO；
- 水平二维切片；
- Fast-LIO 就绪门控。

Cartographer 仍保留在独立的 `cartographer_2d.launch` 中，由就绪门控启动。这样 Fast-LIO 前端和二维建图后端的生命周期边界清晰，并可单独测试。

## RViz 配置

新增 `competition_mapping.rviz`，固定坐标系为 `map`，预配置以下显示项：

- `Map`：`/map` 二维栅格地图；
- `PointCloud2`：`/competition_slam/fastlio/cloud_registered` 三维注册点云；
- `LaserScan`：`/competition_slam/scan_2d` 水平切片；
- `RobotModel`：从 `robot_description` 显示 A1；
- `TF`：显示 `map -> odom -> base_link` 及传感器坐标系；
- `Path`：`/competition_slam/fastlio/path`。

RViz 在 Fast-LIO 和 Cartographer 就绪前允许部分显示项处于等待状态；对应话题和 TF 出现后自动恢复显示，不需要重启 RViz。

## auto.sh 集成和开关

- 新增 `ENABLE_RVIZ`，默认继承 `ENABLE_SLAM`：SLAM 默认开启时 RViz 也默认开启。
- `ENABLE_RVIZ=0 ./auto.sh` 可关闭 RViz。
- RViz 仅在图形界面可用且开关开启时启动，日志写入 `logs/competition_rviz.log`，PID 写入 `logs/competition_rviz.pid`。
- RViz 启动失败时打印中文警告和日志，但不终止 Gazebo、控制器或建图，以免可视化故障破坏仿真任务。
- `auto.sh` 退出时只清理本次脚本启动的 RViz 进程。

## 错误处理

- Fast-LIO 前端进程异常退出时，`mapping.launch` 的 required 节点语义终止该 SLAM 启动链。
- 就绪条件未满足时不启动 Cartographer，并持续输出正在等待的消息类型和计数。
- RViz 缺失或图形环境不可用时只降级为无可视化运行。
- Cartographer 启动失败时错误进入现有 `competition_slam.log`，便于从单一日志定位 SLAM 启动故障。

## 测试与验收

自动测试包括：

1. 有效、递增的里程计与点云达到连续帧数时就绪。
2. 空点云、非有限里程计、零时间戳、重复或倒退时间戳不能触发就绪。
3. `mapping.launch` 启动前端和就绪门控，但不直接包含 Cartographer。
4. 就绪门控启动正确的 Cartographer launch 文件。
5. RViz 配置包含六项指定显示内容及正确话题。
6. `auto.sh` 默认启动 RViz，支持 `ENABLE_RVIZ=0`，并记录日志和 PID。
7. Shell/Python/launch 配置检查与 `competition_slam` 全量回归测试通过。

实际运行验收包括：

- `./auto.sh` 后 RViz 自动出现；
- 按 `2` 让机器人站稳后，Fast-LIO 先产生里程计、点云和轨迹；
- 日志明确显示 Fast-LIO 已就绪，随后启动 Cartographer；
- `/map` 开始发布，RViz 中同时显示二维地图、点云、水平切片、机器人、TF 和轨迹；
- 测试结束后无本次验证遗留的 RViz、SLAM 或 Gazebo 进程。
