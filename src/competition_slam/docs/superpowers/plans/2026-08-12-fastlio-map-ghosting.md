# Fast-LIO 三维累计地图重影抑制实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 缩短雷达扫描窗口，并通过低角速度关键帧和跨关键帧体素确认，减少长走廊运动建图中的墙面重影。

**Architecture:** 雷达桥接器将三个连续 10 Hz 仿真帧编码为一个含 0.2 秒点内时间的 Fast-LIO 输入。独立的 `MappingKeyframeSelector` 根据 `odom -> base` 位姿与扫描窗口 IMU 角速度选择关键帧；`VoxelMapAccumulator` 对单个关键帧先局部去重，再累计不同关键帧观测，只有达到两次观测的体素才发布。

**Tech Stack:** ROS Noetic、C++14、tf2、sensor_msgs、gtest、Python unittest、catkin。

## Global Constraints

- 只修改 `/home/robot/SimEnv/src/competition_slam` 和必要的一键启动集成。
- 不修改机器人模型、控制器或 Fast-LIO 上游源码。
- 不使用 Gazebo 真值参与建图。
- `/use_sim_time=true`，时间判断和输出时间戳只使用 ROS 仿真时间。
- 雷达最小距离保持 0.1 米。
- 体素大小保持 0.08 米，全局最多保存 750000 个候选体素。
- 不使用 Git 工作树、提交或回退；直接修改当前本地文件。

---

## 文件职责

- `include/competition_slam/mapping_keyframe_selector.h`：纯 C++ 关键帧选择接口和状态。
- `src/mapping_keyframe_selector.cpp`：启动引导、位姿阈值和角速度门控算法。
- `test/mapping_keyframe_selector_test.cpp`：关键帧选择的边界行为。
- `include/competition_slam/voxel_map_accumulator.h`、`src/voxel_map_accumulator.cpp`：单关键帧局部体素化、跨关键帧观测计数和确认地图输出。
- `src/voxel_map_accumulator_node.cpp`：IMU 仿真时间窗口、TF 查询、关键帧选择与 ROS 发布。
- `test/voxel_map_accumulator_test.cpp`：跨关键帧确认、帧内去重、内存上限和清空。
- `launch/mapping.launch`、`launch/fast_lio.launch`：三帧扫描窗口与关键帧参数。
- `test/mapping_launch_test.py`：解析 launch 并验证运行参数。
- `README.md`：记录新地图语义和调参入口。

---

### Task 1: 三帧雷达时间窗口

**Files:**
- Modify: `test/mapping_launch_test.py`
- Modify: `launch/mapping.launch`
- Modify: `test/livox_message_bridge_test.cpp`

**Interfaces:**
- Consumes: `LivoxMessageBridge::combineFrames(...)` 现有点内时间编码。
- Produces: 每包三帧、最大 `offset_time=200000000 ns` 的 `/competition_slam/livox`。

- [ ] **Step 1: 修改 launch 解析测试，要求三帧窗口**

将测试名称改为 `test_bridge_uses_non_overlapping_timed_three_frame_windows`，断言 `accumulation_frames` 的 XML 参数为字符串 `"3"`。

- [ ] **Step 2: 添加三帧时间跨度测试**

在桥接器 gtest 中构造时间分别为 `10.0`、`10.1`、`10.2` 秒的三帧，每帧单点偏移为 0，断言组合消息头为 10.0 秒、三个点偏移依次为 `0`、`100000000`、`200000000`。

- [ ] **Step 3: 运行测试并确认按预期失败**

Run:

```bash
python3 -m unittest src/competition_slam/test/mapping_launch_test.py
catkin_make run_tests_competition_slam_gtest_livox_message_bridge_test -j2
```

Expected: launch 测试因实际值仍为 5 失败；三帧组合数学测试通过，作为既有时间编码的刻画测试。

- [ ] **Step 4: 将 `mapping.launch` 的 `accumulation_frames` 改为 3 并同步注释**

只修改参数与“非重叠三帧、0.2 秒窗口”说明，不改变 20 帧 IMU 预热和 0.1 米过滤。

- [ ] **Step 5: 重新运行 Task 1 两个测试并确认通过**

Run: 与 Step 3 相同。Expected: PASS。

---

### Task 2: 可测试的关键帧选择器

**Files:**
- Create: `include/competition_slam/mapping_keyframe_selector.h`
- Create: `src/mapping_keyframe_selector.cpp`
- Create: `test/mapping_keyframe_selector_test.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces:

```cpp
class MappingKeyframeSelector {
 public:
  MappingKeyframeSelector(int bootstrap_keyframes,
                          double minimum_translation,
                          double minimum_yaw_radians,
                          double maximum_angular_speed_rms);
  bool shouldAccept(const geometry_msgs::Pose& odom_from_base,
                    double angular_speed_rms);
  void clear();
  int acceptedKeyframeCount() const;
};
```

- [ ] **Step 1: 创建失败测试，覆盖关键帧全部状态转移**

测试使用手算位姿：

- 静止且低角速度的前两帧返回 true；
- 第三帧仍在原位返回 false；
- 从最后接受位姿平移 0.149 m 返回 false，0.150 m 返回 true；
- 航向变化 2.9° 返回 false，3.0° 返回 true；
- 即使位移超过阈值，角速度 RMS 为 0.51 rad/s 时返回 false；
- 同一位姿随后以 0.10 rad/s 重试时返回 true，证明拒绝帧没有推进基准位姿；
- `clear()` 后重新接受两帧引导。

- [ ] **Step 2: 注册测试目标并运行，确认因接口缺失失败**

Run:

```bash
catkin_make run_tests_competition_slam_gtest_mapping_keyframe_selector_test -j2
```

Expected: FAIL，缺少 `mapping_keyframe_selector.h` 或对应符号。

- [ ] **Step 3: 实现最小选择器**

实现规则：先验证姿态四元数和角速度有限；角速度超过阈值永不接受；接受数量小于 `bootstrap_keyframes` 时直接接受并更新基准；之后计算 XY 平移距离和四元数 yaw 的最短角差，任一达到阈值才接受并更新基准。

- [ ] **Step 4: 运行选择器测试并确认通过**

Run: 与 Step 2 相同。Expected: PASS。

---

### Task 3: 跨关键帧体素确认

**Files:**
- Modify: `include/competition_slam/voxel_map_accumulator.h`
- Modify: `src/voxel_map_accumulator.cpp`
- Modify: `test/voxel_map_accumulator_test.cpp`

**Interfaces:**
- `VoxelMapAccumulator(double voxel_size, std::size_t maximum_voxels, std::uint32_t minimum_keyframe_observations)`。
- `addCloud(...)` 的每次调用代表一个已选择的关键帧。
- `voxelCount()` 返回全部候选体素数。
- 新增 `confirmedVoxelCount()` 返回达到发布阈值的体素数。
- `buildCloud(...)` 只输出确认体素。

- [ ] **Step 1: 重写 gtest 以描述新语义**

添加以下行为测试：

1. 一个关键帧含同一体素的两个点时，候选数为 1、确认数和输出宽度为 0；第二关键帧再次观测后，确认数和输出宽度为 1，输出 X 为两帧质心的等权平均。
2. 第一关键帧有 100 个重复点、第二关键帧有 1 个点时，全局质心仍按两个关键帧等权，而不是按 101 个原始点加权。
3. 两个关键帧落入不同体素时均保持未确认。
4. 候选体素达到上限后忽略新体素，`clear()` 同时清空候选和确认计数。

- [ ] **Step 2: 运行测试并确认因构造函数和行为不匹配失败**

Run:

```bash
catkin_make run_tests_competition_slam_gtest_voxel_map_accumulator_test -j2
```

Expected: FAIL，三参数构造函数/`confirmedVoxelCount()` 缺失。

- [ ] **Step 3: 实现帧内临时体素表和跨帧平均**

`addCloud` 先构造局部 `unordered_map<VoxelKey, VoxelValue>`，用原始点计算该关键帧每个体素的质心。遍历局部表时，每个 key 只让全局 `keyframe_observation_count` 增加一次，并用 `1 / keyframe_observation_count` 更新跨关键帧均值。`buildCloud` 预先统计并只写出计数达到 `minimum_keyframe_observations_` 的条目。

- [ ] **Step 4: 运行体素测试并确认通过**

Run: 与 Step 2 相同。Expected: PASS。

---

### Task 4: IMU 窗口与关键帧接入 ROS 节点

**Files:**
- Modify: `src/voxel_map_accumulator_node.cpp`
- Modify: `launch/fast_lio.launch`
- Modify: `test/mapping_launch_test.py`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Subscribes: `/livox/imu`。
- Looks up: 点云时间的 `odom -> base` 和 `odom -> fastlio_odom`。
- Parameters:

```text
base_frame=base
scan_duration=0.2
bootstrap_keyframes=2
minimum_keyframe_translation=0.15
minimum_keyframe_yaw_degrees=3.0
maximum_angular_speed_rms=0.5
minimum_keyframe_observations=2
```

- [ ] **Step 1: 添加 launch 参数失败测试**

解析 `voxel_map_accumulator_node`，逐项断言上述参数，并保留 `voxel_size=0.08`、`publish_period=1.0`、`maximum_voxels=750000` 断言。

- [ ] **Step 2: 运行 launch 测试并确认缺少参数失败**

Run:

```bash
python3 -m unittest src/competition_slam/test/mapping_launch_test.py
```

Expected: FAIL，缺少 `scan_duration` 等参数。

- [ ] **Step 3: 在节点中加入 IMU 仿真时间缓存**

缓存 `(header.stamp, angular_velocity.length2)`；时间回退时清空。点云时间为扫描结束时刻，选择 `[cloud_stamp - scan_duration, cloud_stamp]` 内样本，计算 `sqrt(mean(length2))`。窗口无样本或末样本早于点云时间超过 0.05 秒时拒绝候选帧并节流告警。缓存只保留最近 2 秒仿真数据。

- [ ] **Step 4: 查询基座位姿并调用关键帧选择器**

对每个点云同时查询：

- `output_frame <- cloud.header.frame_id`，用于点坐标变换；
- `output_frame <- base_frame`，用于关键帧位姿。

只有角速度窗口有效且 `shouldAccept` 返回 true 时调用 `accumulator_->addCloud`。仿真回退和 leveling false 时同时调用选择器 `clear()`、IMU 缓存清空和累计器 `clear()`。

- [ ] **Step 5: 在 launch 中写入精确参数并链接选择器库**

`competition_slam_voxel_map` 同时编译 `mapping_keyframe_selector.cpp`，节点构造三参数累计器与选择器。

- [ ] **Step 6: 运行 launch、选择器和体素测试**

Run:

```bash
python3 -m unittest src/competition_slam/test/mapping_launch_test.py
catkin_make run_tests_competition_slam_gtest_mapping_keyframe_selector_test -j2
catkin_make run_tests_competition_slam_gtest_voxel_map_accumulator_test -j2
```

Expected: 全部 PASS。

---

### Task 5: 文档、完整回归和运行态验收

**Files:**
- Modify: `README.md`
- Modify: `docs/2026-08-12-fastlio-initial-leveling-design.md`

**Interfaces:**
- Documents: 三帧窗口、关键帧门控、两次观测确认和调参话题。

- [ ] **Step 1: 更新使用说明**

说明 `/cloud_registered` 是约 3.33 Hz 的当前注册扫描；`/map` 只包含至少两个低角速度关键帧共同观测的体素。列出六个关键帧参数，并明确它们使用仿真时间。

- [ ] **Step 2: 编译整个功能包**

Run:

```bash
catkin_make --pkg competition_slam -j2
```

Expected: exit code 0，无编译错误。

- [ ] **Step 3: 运行全部自动化测试**

Run:

```bash
python3 -m unittest discover -s src/competition_slam/test -p '*_test.py' -v
catkin_make run_tests_competition_slam -j2
catkin_test_results build/test_results/competition_slam
```

Expected: Python、gtest 全部通过，`catkin_test_results` 报告 0 errors、0 failures。

- [ ] **Step 4: 验证 launch 展开结果**

Run:

```bash
source devel/setup.bash
roslaunch --nodes competition_slam mapping.launch
xmllint --noout src/competition_slam/launch/mapping.launch src/competition_slam/launch/fast_lio.launch
```

Expected: 包含 bridge、Fast-LIO、里程计适配器和体素累计节点，XML 合法。

- [ ] **Step 5: 下一次完整重启后执行运行态验收**

采集 `/competition_slam/fastlio/map` 宽度、局部墙面厚度、关键帧接受/拒绝日志、IMU RMS 和 Gazebo 真值误差。要求机器人静止重复扫描时地图宽度不持续快速增加；走相同长走廊后累计地图局部墙厚应低于旧版实测约 0.205 米。若当前仿真没有按新二进制重新启动，明确报告需要重启，不用旧进程冒充验收结果。
