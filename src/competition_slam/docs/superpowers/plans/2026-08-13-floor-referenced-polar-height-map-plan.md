# 基于楼层地面的极坐标高度地图实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 用固定楼层高度切片、水平角最近点选择和全局射线累积，完全替换旧全局高度滤波地图算法。

**Architecture:** 纯 C++ `FloorReferencedPolarMap` 负责参数校验、高度筛选、角度分桶、最近点选择和栅格射线更新；ROS 节点只负责点云订阅、严格时间戳 TF、数据转换与 `OccupancyGrid` 发布。这样坐标和栅格行为可脱离 Gazebo 做确定性测试。

**Tech Stack:** ROS Noetic、C++14、sensor_msgs、nav_msgs、tf2、GoogleTest、rostest/nosetests。

## Global Constraints

- 只修改 `/home/robot/SimEnv/src/competition_slam` 内文件。
- 输入只使用 `/competition_slam/livox_points`。
- 高度先转换到 `map`，再以固定 `floor_z=0.0` 判断。
- 障碍条件严格为 `0.10 < point_map.z-floor_z <= 0.50`。
- 同一水平角桶只保留水平距离最近的障碍点。
- 地图范围 `x=[-15,15]`、`y=[-4,36.5]`，分辨率 `0.05 m`。
- 只使用输入消息的 ROS 仿真时间戳，不用墙钟，不回退最新 TF。
- 不创建 Git 工作树、不提交 Git。

---

### Task 1: 可测试的固定楼层极坐标栅格算法

**Files:**
- Create: `include/competition_slam/floor_referenced_polar_map.h`
- Create: `src/floor_referenced_polar_map.cpp`
- Create: `test/floor_referenced_polar_map_test.cpp`
- Delete: `include/competition_slam/fixed_floor_height_filter.h`
- Delete: `src/fixed_floor_height_filter.cpp`
- Delete: `test/fixed_floor_height_filter_test.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Produces: `Point3d {double x,y,z;}`。
- Produces: `FloorReferencedPolarMapConfig`，包含楼层高度、上下限、角分辨率、地图边界和栅格分辨率。
- Produces: `FloorReferencedPolarMap::update(sensor_origin, points)` 和只读地图元数据/栅格访问器。

- [ ] **Step 1: 写高度边界与固定楼层失败测试**

测试 `z=0.10` 排除、`z=0.1001` 接收、`z=0.50` 接收、`z=0.5001` 排除；相同点在不同显式 `floor_z` 下得到不同结果。

- [ ] **Step 2: 运行测试确认因新接口不存在而失败**

Run: `catkin_make --pkg competition_slam --make-args floor_referenced_polar_map_test -j2`

- [ ] **Step 3: 写最近点与不同角度桶失败测试**

在同一角度放置 1 m 小障碍和 3 m 墙点，断言只有 1 m 终点为 `100`；不同角度的两个最近点分别成为障碍。

- [ ] **Step 4: 写射线语义失败测试**

断言传感器到终点之间变为 `0`，终点为 `100`，后续射线经过既有障碍时不能把它改成 `0`，未观测区域保持 `-1`。

- [ ] **Step 5: 实现最小纯算法并让新增测试通过**

算法先过滤非有限、范围外和高度不合格点；使用 `atan2(y-origin.y,x-origin.x)` 分桶；每桶保存最小水平距离平方对应点；之后逐桶 Bresenham 更新。

- [ ] **Step 6: 删除旧筛选类并更新 CMake**

用 `competition_slam_floor_referenced_polar_map` 库及测试目标替换 `competition_slam_fixed_floor_height_filter`。

### Task 2: 重写 ROS 全局地图节点

**Files:**
- Modify: `include/competition_slam/global_height_filter_map.h`
- Replace: `src/global_height_filter_map.cpp`
- Modify: `test/mapping_launch_test.py`

**Interfaces:**
- Consumes: `FloorReferencedPolarMap::update(...)`。
- Produces: `/competition_slam/global_height_map` (`nav_msgs/OccupancyGrid`)。

- [ ] **Step 1: 写节点源码和启动契约失败测试**

断言源码仅调用严格时间戳 `lookupTransform(target, source, message.header.stamp, ...)`，不存在 `ros::Time(0)` 回退、动态地面字段或旧逐点 `markFreeRay`。

- [ ] **Step 2: 运行 Python 测试确认旧源码违反契约**

Run: `python3 -m unittest src/competition_slam/test/mapping_launch_test.py`

- [ ] **Step 3: 将 ROS 节点改成薄适配器**

构造时读取配置并初始化纯算法；回调按原始点云时间戳取得唯一 TF，将雷达原点和全部 XYZ 点变换到 `map`，调用 `update`，复制算法栅格到 `OccupancyGrid` 后以原时间戳发布。

- [ ] **Step 4: 运行节点契约测试并修正**

Run: `python3 -m unittest src/competition_slam/test/mapping_launch_test.py`

### Task 3: 启动配置与完整验证

**Files:**
- Modify: `launch/mapping.launch`
- Modify: `launch/truth_mapping.launch`
- Modify: `CMakeLists.txt`

**Interfaces:**
- 两个启动入口向新节点提供完全相同的固定楼层与角度分桶参数。

- [ ] **Step 1: 配置两个 launch**

保留 `floor_z=0.0`、高度 `(0.10,0.50]` 和既有地图范围；增加固定 `angle_increment=0.004363323`（0.25°）。

- [ ] **Step 2: 编译功能包**

Run: `catkin_make --pkg competition_slam -j2`

- [ ] **Step 3: 运行全部 C++ 与 Python 测试**

Run: `catkin_make --pkg competition_slam --make-args run_tests_competition_slam -j2`

Run: `python3 -m unittest discover -s src/competition_slam/test -p '*_test.py'`

- [ ] **Step 4: 检查配置和旧算法残留**

解析两个 launch XML；搜索确认生产文件中不存在 `ground_z_`、`ground_reference_frame`、`base_height_above_ground`、`floor_heights`、`ros::Time(0)` 和旧筛选库名称。

- [ ] **Step 5: 运行时提示**

若旧 `/global_height_filter_map` 仍在运行，不直接杀死 `required=true` 节点；提示用户重新运行一键启动脚本，使新二进制和已清理参数生效。
