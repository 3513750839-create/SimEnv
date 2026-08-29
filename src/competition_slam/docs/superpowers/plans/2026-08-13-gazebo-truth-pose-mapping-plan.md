# Gazebo 真值位姿建图 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 新增一个可切换的真值位姿建图模式，用 Gazebo 的真实基座位姿校正 Fast-LIO 已注册点云，同时保留原有 SLAM 链路。

**Architecture:** 新增纯算法库负责时间同步、SE(3) 位姿组合和体素累积；新增 ROS 节点读取 `/Odometry_gazebo`、Fast-LIO 原始里程计和注册点云，发布 `/competition_slam/truth/odometry` 与 `/competition_slam/truth/map`，不发布会与原系统冲突的 TF。新增独立 launch，通过 `MAPPING_TRUTH_MODE=fastlio_cloud` 选择真值模式；默认 `off`。

**Tech Stack:** ROS Noetic roscpp、nav_msgs、sensor_msgs、tf2、Eigen、GoogleTest、catkin。

## Global Constraints

- 真值模式只用于 Gazebo 仿真误差分析，不作为真实机器人定位算法。
- 原有 `mapping.launch`、Fast-LIO 位姿适配器和原始地图话题保持可用。
- 真值节点不发布 `map -> odom` 或 `odom -> base` TF，避免重复 TF。
- 点云最小距离固定为 0.1 m；时间全部使用 `/clock` 仿真时间。
- 位姿/点云时间差超过 0.05 s 时丢弃该帧，不用墙钟补偿。
- Gazebo 真值话题或 TF 外参不可用时只跳过当前帧，不让原有 SLAM 退出。

---

### Task 1: 定义真值对齐和体素累积的纯算法接口

**Files:**
- Create: `src/competition_slam/include/competition_slam/gazebo_truth_pose_mapping.h`
- Create: `src/competition_slam/src/gazebo_truth_pose_mapping.cpp`
- Create: `src/competition_slam/test/gazebo_truth_pose_mapping_test.cpp`
- Modify: `src/competition_slam/CMakeLists.txt`

**Interfaces:**
- `struct PoseSample { ros::Time stamp; Eigen::Isometry3d pose; };`
- `bool composeTruthFromFastLio(const Eigen::Isometry3d& truth_odom_from_base, const Eigen::Isometry3d& fast_world_from_imu, const Eigen::Isometry3d& imu_from_base, Eigen::Isometry3d* truth_from_fast_world);`
- `bool chooseNearestPose(const std::deque<PoseSample>& samples, const ros::Time& stamp, double max_age, PoseSample* result);`
- `class TruthVoxelMap { void clear(); void insert(const std::vector<Eigen::Vector4f>& points, double voxel_size, std::size_t max_voxels); std::vector<Eigen::Vector4f> snapshot() const; };`

- [ ] **Step 1: Write failing tests for transform composition**

  Build a known base pose, IMU-to-base transform, and Fast-LIO IMU pose. Assert that `composeTruthFromFastLio` maps a point from the Fast-LIO world frame into the expected truth odom frame. Add invalid quaternion/NaN rejection tests.

- [ ] **Step 2: Write failing tests for simulation-time nearest-sample selection**

  Use timestamps `10.00`, `10.04`, and `10.20`; assert a cloud at `10.03` selects `10.04`, while a cloud at `10.30` is rejected with `max_age=0.05`. Add a timestamp rollback test that clears the cache decision.

- [ ] **Step 3: Write failing tests for bounded voxel accumulation**

  Insert duplicate points and assert one voxel remains; insert more than `max_voxels` and assert the result never exceeds the bound. Verify points within 0.1 m of the sensor are filtered before insertion by the caller-facing helper.

- [ ] **Step 4: Implement the minimal pure library**

  Use Eigen `Isometry3d` for transform composition and a `std::deque` nearest-time search. Use integer voxel keys `(floor(x/size), floor(y/size), floor(z/size))` in an unordered map, retaining one representative point per voxel and enforcing `max_voxels`.

- [ ] **Step 5: Build and run the unit test**

  Run:

  ```bash
  make -C build/competition_slam gazebo_truth_pose_mapping_test -j4
  devel/lib/competition_slam/gazebo_truth_pose_mapping_test
  ```

  Expected: all transform, time, and voxel tests pass.

### Task 2: Add the ROS true-pose mapping node

**Files:**
- Create: `src/competition_slam/src/gazebo_truth_pose_mapping_node.cpp`
- Modify: `src/competition_slam/CMakeLists.txt`
- Modify: `src/competition_slam/package.xml`
- Test: `src/competition_slam/test/gazebo_truth_pose_mapping_test.cpp`

**Interfaces:**
- Subscribes: `/Odometry_gazebo`, `/competition_slam/fastlio/raw_odometry`, `/competition_slam/fastlio/cloud_registered`.
- Publishes: `/competition_slam/truth/odometry` (`nav_msgs/Odometry`) and `/competition_slam/truth/map` (`sensor_msgs/PointCloud2`).
- Parameters: `truth_odom_topic`, `fastlio_odometry_topic`, `cloud_topic`, `output_odometry_topic`, `output_map_topic`, `imu_frame`, `base_frame`, `truth_frame`, `maximum_message_age=0.05`, `minimum_range=0.1`, `voxel_size=0.05`, `maximum_voxels=750000`.

- [ ] **Step 1: Add a node-level synchronization test fixture**

  Feed synthetic truth odometry, Fast-LIO odometry, and a one-point cloud through the testable conversion helper. Assert that a point is emitted in truth coordinates only when all timestamps are within 0.05 s; assert stale and missing truth samples produce no output.

- [ ] **Step 2: Implement timestamped caches and simulation-time reset**

  Keep bounded deques for truth and Fast-LIO odometry. On a timestamp decrease, clear both deques and the voxel map. Never use `ros::WallTime` or `event.current_real`.

- [ ] **Step 3: Implement pose composition from the existing TF extrinsic**

  Lookup `imu_frame <- base_frame` at the Fast-LIO odometry stamp. Compose `fast_world_from_base = fast_world_from_imu * imu_from_base`, then compute `truth_from_fast_world = truth_odom_from_base * fast_world_from_base.inverse()` using the Task 1 library.

- [ ] **Step 4: Transform and filter PointCloud2 data**

  Iterate `x/y/z` fields, reject non-finite points and points with range `<0.1 m`, apply `truth_from_fast_world`, and insert the result into the bounded voxel map. Preserve an intensity field when present; otherwise publish intensity `0.0`.

- [ ] **Step 5: Publish truth odometry and map without TF broadcasts**

  Republish the latest Gazebo truth pose with `header.frame_id=odom`, `child_frame_id=base`, and publish the accumulated map in `odom`. Use latched map output and a timer driven by `ros::Time::now()`.

- [ ] **Step 6: Build the node and run focused tests**

  Run `catkin_make --pkg competition_slam` and the new GTest. Expected: node and library compile without adding a second `odom -> base` TF publisher.

### Task 3: Create an independent truth-mapping launch path

**Files:**
- Create: `src/competition_slam/launch/truth_mapping.launch`
- Modify: `src/competition_slam/launch/fast_lio.launch`
- Modify: `src/competition_slam/test/mapping_launch_test.py`

**Interfaces:**
- `truth_mapping.launch` accepts `minimum_range`, `maximum_range`, `truth_odom_topic`, and `output_map_topic`.
- `fast_lio.launch` gains boolean args `enable_odometry_adapter` and `enable_voxel_map`, both defaulting to `true`; the existing `mapping.launch` behavior remains unchanged.

- [ ] **Step 1: Add conditional Fast-LIO child nodes**

  Wrap only `odometry_frame_adapter_node` and `voxel_map_accumulator_node` in the new args. Leave the Fast-LIO frontend and existing defaults unchanged.

- [ ] **Step 2: Add `truth_mapping.launch`**

  Start the existing Livox bridge and Fast-LIO frontend through `fast_lio.launch` with both old consumer nodes disabled, then start `gazebo_truth_pose_mapping_node`. Set `/use_sim_time=true` and pass the 0.1 m minimum range.

- [ ] **Step 3: Add XML tests**

  Assert the new launch disables the two original pose/map consumers, starts the truth node, uses `/Odometry_gazebo`, and leaves `mapping.launch` defaults unchanged.

- [ ] **Step 4: Parse the launch file**

  Run `roslaunch --files competition_slam truth_mapping.launch`. Expected: the launch expands successfully without duplicate adapter or voxel-map nodes.

### Task 4: Add the one-command mode switch

**Files:**
- Modify: `auto.sh`
- Modify: `src/competition_slam/scripts/start_mapping_when_stable.py`
- Modify: `src/competition_slam/test/auto_slam_integration_test.py`

**Interfaces:**
- `MAPPING_TRUTH_MODE=off|fastlio_cloud`, default `off`.

- [ ] **Step 1: Add a normalized environment switch**

  In `auto.sh`, define `MAPPING_TRUTH_MODE="${MAPPING_TRUTH_MODE:-off}"`, reject values other than `off` and `fastlio_cloud`, and export it to the stable-stand gate.

- [ ] **Step 2: Select the launch file after stable stand**

  Keep the existing `mapping.launch` path for `off`; use `truth_mapping.launch` for `fastlio_cloud`. Do not start both paths in one run.

- [ ] **Step 3: Add startup tests**

  Assert the default is `off`, invalid modes fail early, and the two launch commands are mutually exclusive.

- [ ] **Step 4: Run shell and Python checks**

  Run `bash -n auto.sh` and the focused Python tests. Expected: both mode-selection tests pass.

### Task 5: Verify side-by-side mapping behavior

**Files:**
- Modify only files from Tasks 1-4 if a directly identified test or compile defect requires it.

- [ ] **Step 1: Compile the complete package**

  Run `catkin_make --pkg competition_slam` and verify the new executable exists at `devel/lib/competition_slam/gazebo_truth_pose_mapping_node`.

- [ ] **Step 2: Start original mode and verify no truth node**

  Run `MAPPING_TRUTH_MODE=off ./auto.sh`; verify `/competition_slam/fastlio/map` remains available and `/competition_slam/truth/map` is absent.

- [ ] **Step 3: Start truth mode and verify outputs**

  Run `MAPPING_TRUTH_MODE=fastlio_cloud ./auto.sh`; verify `/Odometry_gazebo`, `/competition_slam/truth/odometry`, and `/competition_slam/truth/map` publish with advancing simulation timestamps.

- [ ] **Step 4: Check RViz and TF ownership**

  Confirm the truth node publishes no `map -> odom` or `odom -> base` TF and that the original and truth maps can be displayed simultaneously without duplicate TF warnings.
