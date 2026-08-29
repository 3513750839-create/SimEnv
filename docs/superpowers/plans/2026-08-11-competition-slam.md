# competition_slam 实施计划

> **供执行代理使用：** 必须使用 `superpowers:subagent-driven-development`（推荐）或 `superpowers:executing-plans` 按任务逐项实施。所有步骤使用复选框记录。

**目标：** 建立由 Fast-LIO 提供局部三维里程计、Cartographer 提供二维栅格地图的单楼层在线建图系统，并默认由 `auto.sh` 启动。

**架构：** `competition_slam` 作为薄集成层：将现有 Livox 自定义消息转换为 Fast-LIO 输入，使用 Fast-LIO 去畸变点云生成二维水平切片，并将 Fast-LIO 里程计和切片交给 Cartographer。Fast-LIO 独占 `odom -> base_link`，Cartographer 独占 `map -> odom` 和 `/map`，控制器不订阅 Cartographer 位姿。

**技术栈：** ROS Noetic、Catkin、C++17、PCL、Fast-LIO、Cartographer ROS、`nav_msgs`、`sensor_msgs`、`tf2_ros`、`map_server`、Bash。

## 全局约束

- Fast-LIO 输入固定为 `/livox/lidar2` 与 `/livox/imu`；IMU 使用雷达 IMU，不使用 `/trunk_imu`。
- 从雷达传感器、消息桥接到 Fast-LIO 的最小距离均为 0.1 米。
- 所有 SLAM 节点使用 `/clock` 仿真时间；不得以墙钟替代消息时间戳。
- Fast-LIO 是控制器唯一使用的局部位姿来源；Cartographer 只发布全局地图修正和二维地图。
- Fast-LIO 原始输入不得使用 Gazebo 真值里程计变换后的 `/livox/Pointcloud2`。
- `auto.sh` 默认 `ENABLE_SLAM=1`，`ENABLE_SLAM=0 ./auto.sh` 禁用整套建图。
- 本期不实现多楼层状态机、GPU 重写或 Cartographer 位姿反馈控制。
- 只暂存和提交本计划明确新建或修改的文件；保留工作区所有既有脏文件和构建产物。

---

### 任务 1：记录并验证外部依赖

**文件：**
- 新建：`competition_slam/scripts/check_dependencies.sh`
- 新建：`competition_slam/README.md`
- 引入源码：`src/FAST_LIO/`、`src/cartographer/`、`src/cartographer_ros/`、`src/livox_ros_driver/`

**接口：**
- 输入：ROS Noetic、系统包数据库、官方上游源码。
- 输出：明确的缺失系统包列表和可复现的源码版本记录。

- [ ] **步骤 1：编写依赖检查失败用例**

创建检查脚本，要求以下命令全部存在，否则列出缺失项并返回非零：

```bash
rosversion -d
pkg-config --exists ceres-solver
pkg-config --exists protobuf
command -v protoc
command -v lua5.3
```

- [ ] **步骤 2：运行检查脚本并确认当前环境失败**

运行：

```bash
bash competition_slam/scripts/check_dependencies.sh
```

预期：在缺少 Ceres、Protobuf、Lua、Cartographer 依赖或工具时返回非零并列出名称。

- [ ] **步骤 3：安装确切的缺失系统依赖并引入官方源码**

安装检查脚本列出的包；随后从官方仓库克隆 Fast-LIO、Cartographer、Cartographer ROS 和 Livox ROS driver 到 `src/`。记录每个仓库的 URL、分支和提交号到 `competition_slam/README.md`，并检查所有许可证文件保留在源码目录中。

- [ ] **步骤 4：重新运行依赖检查**

运行：

```bash
bash competition_slam/scripts/check_dependencies.sh
```

预期：退出码为 0，并输出每个工具与库的已检测版本。

- [ ] **步骤 5：提交依赖检查与版本记录**

```bash
git add competition_slam/scripts/check_dependencies.sh competition_slam/README.md
git commit -m "chore: document SLAM dependencies"
```

### 任务 2：创建功能包和 Livox 消息桥接

**文件：**
- 新建：`src/competition_slam/package.xml`
- 新建：`src/competition_slam/CMakeLists.txt`
- 新建：`src/competition_slam/include/competition_slam/livox_message_bridge.h`
- 新建：`src/competition_slam/src/livox_message_bridge.cpp`
- 新建：`src/competition_slam/src/livox_message_bridge_node.cpp`
- 新建：`src/competition_slam/test/livox_message_bridge_test.cpp`

**接口：**
- 消费：`unitree_guide/CustomMsg`，话题 `/livox/lidar2`。
- 产生：`livox_ros_driver/CustomMsg`，话题 `/competition_slam/livox`。
- 保证：扫描 `header`、`timebase`、`point_num`、`lidar_id`、保留字段、每个点的 `offset_time/x/y/z/reflectivity/tag/line` 和点顺序逐一相同；距离小于 0.1 米的点不发布。

- [ ] **步骤 1：写桥接单元测试**

测试构造三点输入：距离 0.05 米、0.10 米、1.0 米；断言输出只保留后两点，且两个保留点的时间、坐标、反射率和线号未变化：

```cpp
const auto output = bridge.filterAndConvert(input, 0.1F);
EXPECT_EQ(output.points.size(), 2U);
EXPECT_EQ(output.points[0].offset_time, input.points[1].offset_time);
EXPECT_FLOAT_EQ(output.points[1].z, input.points[2].z);
```

- [ ] **步骤 2：运行测试并确认因桥接接口不存在而失败**

运行：

```bash
catkin_make run_tests_competition_slam
```

预期：编译失败，报缺少 `LivoxMessageBridge::filterAndConvert` 或对应头文件。

- [ ] **步骤 3：实现最小桥接器和 ROS 节点**

实现纯转换类 `LivoxMessageBridge::filterAndConvert(const unitree_guide::CustomMsg&, float)`；ROS 节点只负责订阅、调用转换和发布。输出 `header.stamp` 必须复制输入而不是调用 `ros::Time::now()`。

- [ ] **步骤 4：运行测试并确认通过**

运行：

```bash
catkin_make run_tests_competition_slam
catkin_test_results build/test_results
```

预期：桥接单测通过，且没有失败的 Catkin 测试 XML。

- [ ] **步骤 5：提交消息桥接**

```bash
git add src/competition_slam
git commit -m "feat: bridge simulated Livox messages for Fast-LIO"
```

### 任务 3：配置并验证 Fast-LIO 局部里程计

**文件：**
- 新建：`src/competition_slam/config/fast_lio_sim.yaml`
- 新建：`src/competition_slam/launch/fast_lio.launch`
- 新建：`src/competition_slam/test/fast_lio_config_test.py`

**接口：**
- 消费：`/competition_slam/livox`、`/livox/imu`、`laser_livox -> livox_imu_link` 静态外参。
- 产生：命名空间 `/competition_slam/fastlio` 下的局部里程计、去畸变配准点云和 `odom -> base_link`。
- 配置：Livox 模式、16 线仿真数据、`blind=0.1`、ROS 仿真时间。

- [ ] **步骤 1：写配置校验测试**

测试读取 YAML 并断言：

```python
assert config['common']['lid_topic'] == '/competition_slam/livox'
assert config['common']['imu_topic'] == '/livox/imu'
assert config['preprocess']['blind'] == 0.1
assert config['preprocess']['lidar_type'] == 1
```

- [ ] **步骤 2：运行测试并确认配置文件不存在而失败**

运行：

```bash
python3 src/competition_slam/test/fast_lio_config_test.py
```

预期：因 YAML 文件不存在而失败。

- [ ] **步骤 3：实现 Fast-LIO 配置和启动文件**

将 Fast-LIO 输入重映射到桥接点云与雷达 IMU；发布帧分别命名为 `odom` 和 `base_link`。启动前检查 `laser_livox`、`livox_imu_link` 与机器人主体之间的 TF 是否可查询；外参缺失时明确报错并不启动估计器。

- [ ] **步骤 4：运行配置测试和短时在线检查**

运行：

```bash
python3 src/competition_slam/test/fast_lio_config_test.py
roslaunch competition_slam fast_lio.launch
```

在另一终端运行：

```bash
rostopic hz /competition_slam/fastlio/odometry
rosrun tf tf_echo odom base_link
```

预期：里程计持续发布，TF 时间戳使用仿真时间且无真值 odom 订阅。

- [ ] **步骤 5：提交 Fast-LIO 集成**

```bash
git add src/competition_slam/config src/competition_slam/launch/fast_lio.launch src/competition_slam/test/fast_lio_config_test.py
git commit -m "feat: configure Fast-LIO for simulated Livox"
```

### 任务 4：生成二维水平激光切片

**文件：**
- 新建：`src/competition_slam/include/competition_slam/horizontal_slice.h`
- 新建：`src/competition_slam/src/horizontal_slice.cpp`
- 新建：`src/competition_slam/src/horizontal_slice_node.cpp`
- 新建：`src/competition_slam/test/horizontal_slice_test.cpp`

**接口：**
- 消费：Fast-LIO 的去畸变机体坐标系点云。
- 产生：`sensor_msgs/LaserScan`，话题 `/competition_slam/scan_2d`，坐标系为 `base_link`。
- 规则：仅保留以雷达水平面为中心的有限高度带内点；量程为 `[0.1, 30.0]` 米；每个方位角保留最近量测。

- [ ] **步骤 1：写水平切片单元测试**

使用包含同一方位角不同距离、过高点、过近点和有效点的输入，断言：

```cpp
EXPECT_FLOAT_EQ(scan.ranges[0], 1.0F);
EXPECT_TRUE(std::isinf(scan.ranges[1]));
EXPECT_EQ(scan.header.frame_id, "base_link");
```

- [ ] **步骤 2：运行测试并确认因切片接口不存在而失败**

运行：

```bash
catkin_make run_tests_competition_slam
```

预期：编译失败，提示缺少 `HorizontalSliceProjector`。

- [ ] **步骤 3：实现投影器和节点**

实现 `HorizontalSliceProjector::project`，参数包含高度带、角度分辨率、0.1 米最小量程和 30 米最大量程。节点复制输入点云时间戳到 LaserScan，不能以当前时间替代扫描时间。

- [ ] **步骤 4：运行单元测试和实时话题检查**

运行：

```bash
catkin_make run_tests_competition_slam
rostopic echo -n 1 /competition_slam/scan_2d
```

预期：测试通过，实时扫描具有 `base_link` 帧、0.1 米最小量程和非空有效量测。

- [ ] **步骤 5：提交二维切片节点**

```bash
git add src/competition_slam/include/competition_slam/horizontal_slice.h src/competition_slam/src/horizontal_slice.cpp src/competition_slam/src/horizontal_slice_node.cpp src/competition_slam/test/horizontal_slice_test.cpp
git commit -m "feat: add Fast-LIO point cloud horizontal slicer"
```

### 任务 5：配置 Cartographer 二维地图与保存接口

**文件：**
- 新建：`src/competition_slam/config/cartographer_2d.lua`
- 新建：`src/competition_slam/launch/cartographer_2d.launch`
- 新建：`src/competition_slam/scripts/save_map.sh`
- 新建：`src/competition_slam/test/cartographer_config_test.py`

**接口：**
- 消费：`/competition_slam/scan_2d` 和 `/competition_slam/fastlio/odometry`。
- 产生：`/map`、`map -> odom`、Cartographer 状态文件和显式保存的 `map.pgm`/`map.yaml`。
- 配置：二维轨迹、`use_odometry=true`、`use_imu_data=false`、地图分辨率 0.05 米；不得发布供控制器使用的替代 odom。

- [ ] **步骤 1：写 Cartographer 配置校验测试**

测试 Lua 内容包含下列必要设置：

```python
assert 'use_odometry = true' in config
assert 'use_imu_data = false' in config
assert 'resolution = 0.05' in config
assert 'map_frame = "map"' in config
assert 'odom_frame = "odom"' in config
```

- [ ] **步骤 2：运行测试并确认配置文件不存在而失败**

运行：

```bash
python3 src/competition_slam/test/cartographer_config_test.py
```

预期：因 Lua 文件不存在而失败。

- [ ] **步骤 3：实现 Cartographer 配置、启动文件和安全保存脚本**

启动文件只订阅切片和 Fast-LIO odom。保存脚本要求地图基名参数，检查目标 PGM/YAML 均不存在后调用地图保存工具；若任一目标存在则返回非零，不覆盖旧地图。

- [ ] **步骤 4：运行配置测试和地图保存检查**

运行：

```bash
python3 src/competition_slam/test/cartographer_config_test.py
roslaunch competition_slam cartographer_2d.launch
rostopic echo -n 1 /map
bash src/competition_slam/scripts/save_map.sh /tmp/competition_map
test -s /tmp/competition_map.pgm
test -s /tmp/competition_map.yaml
```

预期：地图分辨率为 0.05 米，地图非空，保存产生两个非空文件；再次使用同一名称返回非零。

- [ ] **步骤 5：提交 Cartographer 集成**

```bash
git add src/competition_slam/config/cartographer_2d.lua src/competition_slam/launch/cartographer_2d.launch src/competition_slam/scripts/save_map.sh src/competition_slam/test/cartographer_config_test.py
git commit -m "feat: add Cartographer 2D map integration"
```

### 任务 6：整合启动文件与 auto.sh

**文件：**
- 新建：`src/competition_slam/launch/mapping.launch`
- 修改：`auto.sh`
- 新建：`src/competition_slam/test/mapping_launch_test.py`

**接口：**
- 消费：Gazebo 已发布的 `/clock`、`/livox/lidar2`、`/livox/imu` 与静态 TF。
- 产生：桥接、Fast-LIO、切片、Cartographer 和 `/map` 的统一启动。
- 行为：默认 `ENABLE_SLAM=1`；禁用时不得启动任一 SLAM 进程；启用时将 PID/日志加入现有清理路径。

- [ ] **步骤 1：写启动脚本行为测试**

测试静态检查 `auto.sh` 同时具有默认值和禁用路径：

```python
assert 'ENABLE_SLAM="${ENABLE_SLAM:-1}"' in script
assert 'roslaunch competition_slam mapping.launch' in script
assert 'if [ "$ENABLE_SLAM" = "1" ]' in script
```

- [ ] **步骤 2：运行测试并确认因 SLAM 启动逻辑不存在而失败**

运行：

```bash
python3 src/competition_slam/test/mapping_launch_test.py
```

预期：断言失败，指出 `ENABLE_SLAM` 或 SLAM launch 命令不存在。

- [ ] **步骤 3：实现总启动文件和 auto.sh 集成**

`mapping.launch` 按桥接、Fast-LIO、切片、Cartographer 顺序启动，并对上游输入使用明确重映射。`auto.sh` 在 Gazebo 传感器可用后后台启动总 launch，记录 `logs/competition_slam.log` 和 `logs/competition_slam.pid`；清理函数只停止该 PID 及其子进程。

- [ ] **步骤 4：运行启动行为测试和禁用回归测试**

运行：

```bash
python3 src/competition_slam/test/mapping_launch_test.py
ENABLE_SLAM=0 ./auto.sh
```

预期：静态测试通过；禁用模式中没有 `competition_slam`、Fast-LIO 或 Cartographer 进程。

- [ ] **步骤 5：运行默认端到端检查**

运行：

```bash
./auto.sh
rostopic echo -n 1 /map
rosrun tf tf_echo odom base_link
rosrun tf tf_echo map odom
```

预期：四足控制器保持可用，Fast-LIO 局部 TF 与 Cartographer 地图修正 TF 均持续发布，`/map` 非空。

- [ ] **步骤 6：提交启动集成**

```bash
git add auto.sh src/competition_slam/launch/mapping.launch src/competition_slam/test/mapping_launch_test.py
git commit -m "feat: start competition SLAM from auto script"
```

### 任务 7：最终验证与运行说明

**文件：**
- 修改：`src/competition_slam/README.md`

**接口：**
- 输入：已运行的完整建图栈。
- 输出：可复现的启动、检查、保存和禁用说明。

- [ ] **步骤 1：执行完整构建和所有测试**

运行：

```bash
catkin_make
catkin_make run_tests_competition_slam
catkin_test_results build/test_results
git diff --check
```

预期：构建成功、`competition_slam` 测试无失败、差异检查无空白错误。若其他既有包失败，记录其包名和错误，不修改无关源码。

- [ ] **步骤 2：写入实际运行说明**

README 必须提供以下命令及其预期结果：

```bash
./auto.sh
ENABLE_SLAM=0 ./auto.sh
rostopic echo -n 1 /map
bash src/competition_slam/scripts/save_map.sh /tmp/competition_map
```

- [ ] **步骤 3：提交运行说明**

```bash
git add src/competition_slam/README.md
git commit -m "docs: add competition SLAM runbook"
```
