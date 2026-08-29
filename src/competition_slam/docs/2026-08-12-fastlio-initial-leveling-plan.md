# Fast-LIO 初始地图重力校平实现计划

**目标：** 使用稳定雷达 IMU 重力方向建立水平 `odom`，让 RViz 不再跟随机身倾斜，并确保校平完成后才自动进入 RL 控制。

**架构：** `odometry_frame_adapter` 在固定站姿期间累计稳定 IMU 样本，使用平均重力与雷达 IMU 到基座的静态外参构造初始基座姿态，再计算 `odom -> fastlio_odom`。节点以锁存布尔话题发布校平状态，`controller_autopilot` 将其加入 Fast-LIO 就绪条件。RViz 的固定坐标和相机目标都使用 `odom`。

**技术栈：** ROS Noetic、C++14、tf2、Python 3、RViz YAML、gtest、unittest。

## 全局约束

- 只修改 `/home/robot/SimEnv/src/competition_slam` 和 `/home/robot/SimEnv/auto.sh`。
- 不修改机器人模型、四足控制器或 Fast-LIO 上游源码。
- `/use_sim_time=true`，消息和 TF 不使用墙钟时间戳。
- 雷达最小距离继续保持 0.1 米。
- 不使用 Git 工作树、提交或回退。

## 任务 1：可测试的重力校平数学

**文件：**

- 修改：`include/competition_slam/odometry_frame_adapter.h`
- 修改：`src/odometry_frame_adapter.cpp`
- 修改：`test/odometry_frame_adapter_test.cpp`

**接口：**

- 新增 `gravityAlignedInitialBasePose(linear_acceleration, imu_from_base)`，返回以初始位置为原点、Z 轴与重力反方向对齐、X 轴沿初始基座前向水平投影的 `geometry_msgs::Pose`。
- 无效或退化输入由 `isGravityAlignmentUsable(...)` 拒绝，节点不会建立 TF。

**步骤：**

1. 添加斜装 IMU、轻微俯仰基座和无效重力输入测试。
2. 运行 `catkin_make run_tests_competition_slam_gtest_odometry_frame_adapter_test`，确认新测试因接口缺失而失败。
3. 使用正交基构造重力对齐旋转：IMU 中的 Z 轴取归一化加速度，X 轴取基座前向在水平面上的投影，Y 轴由叉乘得到。
4. 重新运行目标测试并确认通过。

## 任务 2：稳定样本门控和校平状态

**文件：**

- 修改：`src/odometry_frame_adapter_node.cpp`
- 修改：`launch/fast_lio.launch`
- 修改：`test/fast_lio_config_test.py`

**接口：**

- 节点累计至少 `required_stationary_imu_samples=100` 个连续稳定样本。
- 锁存发布 `/competition_slam/fastlio/leveling_ready`（`std_msgs/Bool`）。
- 时间戳倒退或稳定条件中断时，未完成的样本窗口清零。

**步骤：**

1. 在配置测试中要求新阈值和校平状态话题，运行确认失败。
2. 在适配器节点增加稳定样本累计、平均加速度、时间回退处理与锁存状态发布。
3. 第一帧原始里程计仅在稳定重力可用时建立对齐，否则节流告警并等待。
4. 运行配置和 C++ 测试确认通过。

## 任务 3：自动控制等待校平完成

**文件：**

- 修改：`scripts/controller_autopilot.py`
- 修改：`test/controller_autopilot_test.py`

**接口：**

- `observe_slam_ready(leveling_ready, odometry_count, pointcloud_count, point_count)`。
- 订阅 `/competition_slam/fastlio/leveling_ready`。

**步骤：**

1. 添加“点云和里程计满足但校平为假时不发送 4”的测试，运行确认失败。
2. 将校平状态加入自动进入 RL 的必要条件。
3. 校平状态从假变真时清空计数，确保统计的是校平后的新输出。
4. 运行控制代理测试确认通过。

## 任务 4：RViz 水平观察坐标

**文件：**

- 修改：`config/competition_mapping.rviz`
- 修改：`test/rviz_config_test.py`

**步骤：**

1. 修改测试，要求 Orbit `Target Frame=odom`，运行确认旧配置失败。
2. 将 RViz 相机目标改为 `odom`，保持 Fixed Frame 为 `odom`。
3. 运行 RViz YAML 测试和解析检查。

## 任务 5：完整验证

1. 运行全部 `competition_slam` Python 测试。
2. 运行 C++ gtest 和 `catkin_make --pkg competition_slam -j2`。
3. 解析 `mapping.launch`，确认没有 Cartographer 节点。
4. 一键启动后检查校平状态、两个 TF 和三维点云 frame。
5. 在 `odom` 中拟合低处平面，目标倾角小于 1°；若当前仿真已运动导致无法复现初始化，则报告需要用户重新启动后的现场验证项，不伪造结果。

## 任务 6：绝对航向与累计三维地图

1. 增加绝对 IMU 四元数与 IMU—基座外参组合测试，覆盖 45° 安装俯仰和 90° 世界航向。
2. 稳定阶段同时平均有效 IMU 四元数，使用完整绝对姿态建立 `odom`，不再把初始机头方向当作地图 X 轴。
3. 新增可测试的 0.08 米体素累计器和节点；限制为 750000 个体素，每 1 秒仿真时间发布完整地图。
4. RViz 与自动控制代理改为等待并显示 `/competition_slam/fastlio/map`。
5. 仿真时间回退或校平失效时清空累计地图，不混合两次运行的数据。
