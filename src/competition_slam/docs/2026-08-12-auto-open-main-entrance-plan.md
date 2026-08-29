# 一键启动自动打开主入口门实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**目标：** `auto.sh` 启动楼栋控制服务后，可靠等待并自动打开 `main_entrance`，失败时终止启动并显示诊断信息。

**架构：** 将等待服务、发送开门请求和校验响应封装为 `competition_slam` 内的独立 shell 工具；`auto.sh` 在启动楼栋控制服务后同步调用。工具以 `rosservice` 为边界，可使用受控假 `rosservice` 进行真实进程级测试，不依赖完整 Gazebo。

**技术栈：** Bash、ROS Noetic `rosservice`、Python `unittest`。

## 全局约束

- 只修改 `/home/robot/SimEnv/auto.sh` 和 `/home/robot/SimEnv/src/competition_slam`。
- 只打开 `main_entrance`，不打开 `elevator_floor_*`。
- `START_BUILDING_CONTROL=0` 时完全跳过自动开门。
- 等待使用墙钟，最长 30 秒；服务调用使用有限超时。
- 不使用 Git 工作树、分支或提交。

---

### 任务 1：实现并接入主入口自动开门

**文件：**

- 新建：`/home/robot/SimEnv/src/competition_slam/scripts/open_main_entrance.sh`
- 新建：`/home/robot/SimEnv/src/competition_slam/test/open_main_entrance_test.py`
- 修改：`/home/robot/SimEnv/src/competition_slam/CMakeLists.txt`
- 修改：`/home/robot/SimEnv/src/competition_slam/test/auto_slam_integration_test.py`
- 修改：`/home/robot/SimEnv/auto.sh`

**接口：**

- 输入：`open_main_entrance.sh [service_wait_timeout_seconds]`，默认 `30`。
- 环境变量：`DOOR_CONTROL_CALL_TIMEOUT`，默认 `10` 秒。
- 成功：服务响应为 `accepted: True` 且 `state: "open"`，退出码 `0`。
- 失败：服务未注册、调用超时、拒绝请求或状态不是 `open`，退出码非 `0`。

- [ ] **步骤 1：编写失败测试**

  在临时目录创建受控 `rosservice` 可执行文件，运行真实的 `open_main_entrance.sh`。成功用例要求它先查询服务列表，再发送且只发送 `{door_id: 'main_entrance', open: true}`；拒绝用例要求脚本返回非零。集成测试要求 `auto.sh` 仅在 `START_BUILDING_CONTROL=1` 分支内调用该工具，并且调用位置在 `run_junior_ctrl` 之前。

- [ ] **步骤 2：验证测试因功能缺失而失败**

  运行：

  ```bash
  python3 /home/robot/SimEnv/src/competition_slam/test/open_main_entrance_test.py
  python3 /home/robot/SimEnv/src/competition_slam/test/auto_slam_integration_test.py
  ```

  预期：第一个测试因工具不存在而失败，第二个测试因 `auto.sh` 没有自动开门调用而失败。

- [ ] **步骤 3：编写最小实现**

  工具用 `SECONDS` 循环和 `rosservice list` 等待 `/set_door_state`，随后使用 `timeout --foreground` 调用服务并严格校验响应。`auto.sh` 启动楼栋控制进程后同步执行工具；失败时打印 `logs/building_control.log` 尾部并退出。

- [ ] **步骤 4：验证测试和语法通过**

  运行：

  ```bash
  python3 /home/robot/SimEnv/src/competition_slam/test/open_main_entrance_test.py
  python3 /home/robot/SimEnv/src/competition_slam/test/auto_slam_integration_test.py
  bash -n /home/robot/SimEnv/auto.sh
  bash -n /home/robot/SimEnv/src/competition_slam/scripts/open_main_entrance.sh
  ```

  预期：全部通过。

- [ ] **步骤 5：执行完整 competition_slam 回归测试**

  运行：

  ```bash
  source /opt/ros/noetic/setup.bash
  source /home/robot/SimEnv/devel/setup.bash
  catkin_make run_tests_competition_slam -j2
  catkin_test_results /home/robot/SimEnv/build/test_results/competition_slam
  ```

  预期：零失败、零错误。

- [ ] **步骤 6：运行时验收**

  用最小传感器配置启动 `auto.sh`，等待终端显示主入口已打开；查询 `dynamic_main_entrance::left_panel` 和 `right_panel` 的 Gazebo 链接状态，确认门板位于配置中的打开位置。验收结束后安全停止本轮进程。

