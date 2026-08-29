# RViz 自动显示与 Fast-LIO 就绪后建图实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 一键启动时自动打开预配置 RViz，并在 Fast-LIO 有效里程计和注册点云连续输出后才启动 Cartographer 2D。

**Architecture:** 保留现有站姿与 IMU 稳定门控作为整个 SLAM 前端的入口；`mapping.launch` 只启动 Fast-LIO 前端、消息桥、水平切片和新就绪门控。就绪门控独立校验两个 Fast-LIO 输出流，满足条件后以 `exec` 启动现有 `cartographer_2d.launch`。RViz 由 `auto.sh` 独立启动，加载功能包内固定配置，显示失败不影响仿真与 SLAM。

**Tech Stack:** ROS Noetic、rospy、roslaunch XML、RViz 配置 YAML、Python unittest/nosetests、Bash。

## 全局约束

- 只修改 `/home/robot/SimEnv/auto.sh` 与 `/home/robot/SimEnv/src/competition_slam`。
- 不使用 Git、分支或独立工作树，直接修改当前本地文件。
- SLAM 数据和就绪判断使用 ROS 仿真时间，绝不把墙钟写入传感器或 SLAM 消息。
- 里程计和点云默认各需连续 3 帧有效、非零且严格递增的时间戳。
- Fast-LIO 未就绪前不得启动 Cartographer。
- RViz 默认随 SLAM 开启，可用 `ENABLE_RVIZ=0` 禁用；RViz 故障不得终止仿真。

---

### 任务 1：Fast-LIO 数据就绪判定器

**文件：**

- 新建：`src/competition_slam/scripts/start_cartographer_when_fastlio_ready.py`
- 新建：`src/competition_slam/test/fastlio_ready_gate_test.py`
- 修改：`src/competition_slam/CMakeLists.txt`

**接口：**

- `ConsecutiveValidMessages(required_count: int)`：维护单个消息流的连续有效帧状态。
- `observe(stamp_nsec: int, valid: bool) -> bool`：接收一帧并返回该消息流是否达到就绪阈值。
- `odometry_is_valid(message: nav_msgs.msg.Odometry) -> bool`：检查非零时间戳、有限位置与有限姿态。
- `pointcloud_is_valid(message: sensor_msgs.msg.PointCloud2) -> bool`：检查非零时间戳和非空点云。
- `cartographer_command() -> list[str]`：返回 `roslaunch competition_slam cartographer_2d.launch`。

- [ ] **步骤 1：先写会失败的就绪判定测试**

  测试用手工构造的 ROS 消息验证：3 帧严格递增有效消息达到就绪；零时间戳、NaN 里程计、空点云、重复和倒退时间戳会清零；启动命令指向正确 launch 文件。

- [ ] **步骤 2：运行测试并确认因脚本尚不存在而失败**

  运行：

  ```bash
  source /opt/ros/noetic/setup.bash
  python3 src/competition_slam/test/fastlio_ready_gate_test.py
  ```

  预期：导入目标脚本失败。

- [ ] **步骤 3：实现最小就绪门控**

  门控分别订阅 `/competition_slam/fastlio/odometry` 和 `/competition_slam/fastlio/cloud_registered_body`；两个计数器都就绪后输出中文日志并执行：

  ```python
  os.execvp("roslaunch", cartographer_command())
  ```

  等待时每 5 秒输出两个计数，ROS 关闭时正常退出。

- [ ] **步骤 4：注册安装和测试目标并验证变绿**

  在 `CMakeLists.txt` 中添加 `catkin_add_nosetests(test/fastlio_ready_gate_test.py)`，并将脚本加入 `catkin_install_python`。重新运行任务 1 测试，预期全部通过。

---

### 任务 2：拆分 Fast-LIO 前端和 Cartographer 后端启动时序

**文件：**

- 修改：`src/competition_slam/launch/mapping.launch`
- 修改：`src/competition_slam/test/mapping_launch_test.py`

**接口：**

- `mapping.launch` 直接包含 `fast_lio.launch`，不直接包含 `cartographer_2d.launch`。
- `mapping.launch` 启动 `start_cartographer_when_fastlio_ready.py`，参数 `required_message_count=3`。
- 门控节点由 roslaunch 管理，并在就绪后保持同一 PID 执行 Cartographer launch。

- [ ] **步骤 1：修改启动行为测试并确认失败**

  将原“同时包含两个 launch”断言改为：只包含 `fast_lio.launch`；存在类型为 `start_cartographer_when_fastlio_ready.py` 的 required 节点；阈值为 3。运行：

  ```bash
  python3 src/competition_slam/test/mapping_launch_test.py
  ```

  预期：当前 `mapping.launch` 仍直接包含 Cartographer，测试失败。

- [ ] **步骤 2：最小修改 mapping.launch**

  删除直接包含 `cartographer_2d.launch` 的元素，在水平切片节点之后添加就绪门控节点及参数，不改变现有 TF、距离过滤或切片配置。

- [ ] **步骤 3：重新运行任务 1、2 测试**

  运行两个 Python 测试，预期全部通过。

---

### 任务 3：建立完整 RViz 建图配置

**文件：**

- 新建：`src/competition_slam/config/competition_mapping.rviz`
- 新建：`src/competition_slam/test/rviz_config_test.py`
- 修改：`src/competition_slam/CMakeLists.txt`
- 修改：`src/competition_slam/package.xml`

**接口：**

- 固定坐标系：`map`。
- 显示项：`rviz/Map`、`rviz/PointCloud2`、`rviz/LaserScan`、`rviz/RobotModel`、`rviz/TF`、`rviz/Path`。
- 话题：`/map`、`/competition_slam/fastlio/cloud_registered`、`/competition_slam/scan_2d`、`/competition_slam/fastlio/path`。

- [ ] **步骤 1：写配置行为测试并确认失败**

  使用 `yaml.safe_load` 解析真实 RViz 文件，按显示类寻找各显示项并核对固定坐标系和话题；因配置尚不存在，测试应失败。

- [ ] **步骤 2：编写最小有效 RViz 配置**

  采用 RViz Noetic 配置格式，使用俯视/斜俯视视角，地图半透明、三维点云按高度着色、二维切片使用醒目颜色，并启用机器人、TF 和轨迹显示。

- [ ] **步骤 3：声明 RViz 运行依赖并注册测试**

  `package.xml` 添加 `<exec_depend>rviz</exec_depend>`；`CMakeLists.txt` 添加 RViz 配置测试。现有 `install(DIRECTORY config launch ...)` 自动安装新配置。

- [ ] **步骤 4：运行配置测试并确认通过**

  运行：

  ```bash
  python3 src/competition_slam/test/rviz_config_test.py
  ```

---

### 任务 4：把 RViz 自动启动接入 auto.sh

**文件：**

- 修改：`/home/robot/SimEnv/auto.sh`
- 修改：`src/competition_slam/test/auto_slam_integration_test.py`

**接口：**

- `ENABLE_RVIZ="$(as_ros_bool "${ENABLE_RVIZ:-$ENABLE_SLAM}")"`。
- `start_competition_rviz()` 在 `DISPLAY` 或 `WAYLAND_DISPLAY` 可用且 `rviz` 命令存在时后台启动 RViz。
- 日志：`logs/competition_rviz.log`；PID：`logs/competition_rviz.pid`。
- `RVIZ_PID` 由退出清理函数回收。

- [ ] **步骤 1：写真实脚本启动测试并确认失败**

  为 `start_competition_rviz()` 使用可控的临时 `rviz` 可执行文件运行抽取出的启动脚本行为，验证启用时收到 `-d <绝对配置路径>`、日志/PID 被创建，禁用或无显示环境时不启动。若现有 Bash 结构不适合进程级测试，则将 RViz 启动封装为 `competition_slam/scripts/start_rviz.sh`，由测试直接运行该生产脚本；不要只检查源码字符串。

- [ ] **步骤 2：实现 RViz 启动和降级处理**

  在机器人生成后启动 RViz。启动后短暂检查进程是否立即退出；若退出则打印中文警告并显示日志尾部，但继续执行。退出清理只终止本次记录的 RViz PID。

- [ ] **步骤 3：更新一键启动集成测试**

  保留现有集成断言，并验证默认值继承 SLAM、关闭开关路径和生产 RViz 启动脚本调用关系。

- [ ] **步骤 4：运行脚本测试和语法检查**

  ```bash
  python3 src/competition_slam/test/auto_slam_integration_test.py
  bash -n auto.sh
  bash -n src/competition_slam/scripts/start_rviz.sh
  ```

---

### 任务 5：文档、全量回归和实际运行验收

**文件：**

- 修改：`src/competition_slam/README.md`

**接口：** 无新增程序接口。

- [ ] **步骤 1：更新运行说明**

  说明 RViz 默认自动启动、`ENABLE_RVIZ=0`、Fast-LIO 就绪条件、显示话题、日志位置和观察顺序。

- [ ] **步骤 2：执行静态与全量测试**

  ```bash
  source /opt/ros/noetic/setup.bash
  source devel/setup.bash
  python3 -m py_compile \
    src/competition_slam/scripts/start_cartographer_when_fastlio_ready.py
  bash -n auto.sh
  bash -n src/competition_slam/scripts/start_rviz.sh
  catkin_make run_tests_competition_slam -j2
  catkin_test_results build/test_results/competition_slam
  ```

  预期：0 errors、0 failures。

- [ ] **步骤 3：执行真实一键启动验收**

  运行 `./auto.sh`，确认 RViz 进程及配置加载成功；按 `2` 后观察 Fast-LIO 话题先出现，日志再显示就绪并启动 Cartographer；确认 `/map` 有消息且 RViz 六项显示均有数据。

- [ ] **步骤 4：清理验证进程并复查**

  正常中断本次测试，确认无本次启动遗留的 RViz、Fast-LIO、Cartographer、Gazebo 和楼栋控制进程；重新运行关键测试后再报告完成。
