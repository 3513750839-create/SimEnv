# 一键启动后自动打开主入口门——设计说明

## 目标

运行 `/home/robot/SimEnv/auto.sh` 时，在楼栋门控服务可用后自动打开主入口门
`main_entrance`。不自动打开任何电梯厅门。

## 修改范围

- 只修改 `/home/robot/SimEnv/auto.sh`。
- 只在 `/home/robot/SimEnv/src/competition_slam/test` 中补充启动脚本回归测试。
- 不修改楼栋生成器、门控服务或 Gazebo 模型。
- 不使用 Git 工作树、分支或提交。

## 启动流程

1. `auto.sh` 按现有流程生成场景并启动 Gazebo。
2. 启动 `building_generator_classic_control` 门/电梯控制服务。
3. 在墙钟时间内最多等待 30 秒，直到 `/set_door_state` 服务注册。
4. 调用服务：`door_id=main_entrance`、`open=true`。
5. 仅当响应同时包含 `accepted: True` 和 `state: "open"` 时视为成功。
6. 成功后继续启动机器狗控制器；失败则输出门控日志并退出，防止出现“启动成功但入口门关闭”的假成功状态。

## 配置与边界

- 自动开门默认启用。
- 当 `START_BUILDING_CONTROL=0` 时不等待、不调用开门服务。
- 本功能只处理 `main_entrance`，不遍历 `door_config.yaml`，也不读取裁判真值。
- 等待服务使用墙钟和外部超时命令，不依赖暂停状态下不会推进的 `/clock`。
- 主入口门没有慢速动画时长，因此服务调用应立即完成；调用本身仍设置有限超时，避免启动永久卡住。

## 测试与验收

- 静态回归测试确认启动脚本：
  - 等待 `/set_door_state`；
  - 只请求打开 `main_entrance`；
  - 在机器狗控制器启动前完成自动开门；
  - `START_BUILDING_CONTROL=0` 时跳过自动开门。
- `bash -n auto.sh` 必须通过。
- 运行时验收：执行一键启动脚本后，终端显示主入口开门成功，并通过 Gazebo 链接位姿确认左右门板处于打开位置。

