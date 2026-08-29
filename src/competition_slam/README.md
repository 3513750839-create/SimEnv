# competition_slam

本功能包将 Gazebo 中的 Livox 点云与雷达 IMU 接入 Fast-LIO，由 Fast-LIO 提供实时位姿和注册点云；运行链路不再启动 Cartographer，也不保留全局三维累积地图，只输出全局高度滤波二维栅格和机器人附近的局部高程图。

## 数据流与坐标系

- `/livox/lidar2`（`unitree_guide/CustomMsg`）经过桥接和距离过滤后发布为 `/competition_slam/livox`（`livox_ros_driver/CustomMsg`）。
- 0.1 米以内的雷达点会被丢弃，最大量程默认限制为 30 米。
- Fast-LIO 使用 `/competition_slam/livox` 和雷达 IMU `/livox/imu` 解算三维位姿与注册点云。
- Fast-LIO 原始世界坐标系为 `fastlio_odom`。适配器根据第一帧位姿建立 `odom -> fastlio_odom` 对齐，并发布完整六自由度的 `odom -> base`。
- 默认真值模式中，`map` 保持 Gazebo 建筑世界坐标；`odom` 原点与方向固定为机器人生成瞬间的 `base` 位姿（默认 `map` 中位置 `0,-3.2,0.6`、yaw `90°`），因此出生瞬间 `odom -> base` 为单位变换。全局二维地图继续在 `map` 中发布，局部高程点云在 `odom` 中发布并由固定 `map -> odom` 显示。
- `/competition_slam/fastlio/cloud_registered` 是 Fast-LIO 的当前帧注册点云，保留在 `fastlio_odom` 中。真值建图模式会等待该帧对应的 Fast-LIO 位姿和 Gazebo 真值位姿，再直接校正到 `odom`，输出 `/competition_slam/fastlio/filtered_cloud`。
- 校正点云前会在该帧对应的 `base` 坐标系内删除 A1 自身包围盒（x=-0.35～0.40 m、y=-0.23～0.23 m、z=-0.45～0.20 m），避免机器人登上 8 cm 台阶后腿部和腹部进入固定的 13～50 cm 障碍高度带。
- `/competition_slam/fastlio/map` 默认不发布；全局三维累积体素地图已关闭，以降低 CPU、内存和点云显示负载。
- `/competition_slam/fastlio/corrected_path` 直接累计已校正的 `odom -> base`
  位姿，Path 及每个轨迹点都使用非零仿真时间戳。RViz 不再显示
  会随动态 `odom -> fastlio_odom` 整体移动的原始 Fast-LIO Path。
- 真值模式下使用两条独立的二维射线通道：`/competition_slam/scan` 截取离当前楼层地面 `0.13～0.50 m` 的最近点，只负责障碍端点；`/competition_slam/visibility_scan` 截取 `-0.05～0.08 m` 的真实近地面回波，只负责沿途自由空间。两者都使用 `competition_floor_scan` 和相同的水平角分辨率。
- `/competition_slam/global_height_map` 合并障碍射线和可见地面射线：未确认区为灰色、真实可见的沿途区域为白色、`0.13～0.50 m` 障碍端点为黑色。不盲信 `+inf` 并不将视野外区域清到最大量程；同角度有障碍时，可见地面射线在障碍前截断，且障碍证据最后写入，防止穿墙清除。
- `/competition_slam/local_elevation/map` 是机器人附近的局部累计高程点云：只使用 Livox 雷达；当前 5 m × 5 m 窗口内的三维体素持续累积且不按时间消失，离开窗口才清除，不订阅 RealSense 深度或全局三维地图。
- 全部传感器消息和 SLAM 输出使用 Gazebo `/clock` 仿真时间；启动超时可以使用墙钟，但不会把墙钟写入 SLAM 消息。

## 构建与启动

```bash
cd /home/robot/SimEnv
bash src/competition_slam/scripts/check_dependencies.sh
catkin_make -j2
source devel/setup.bash
./auto.sh
```

一键启动后，Gazebo 与 RViz 默认自动打开，并按顺序执行：机器狗自动站立 → 固定站姿稳定后启动 Fast-LIO 和二维建图 → `/scan`、局部高程图和二维栅格都产生后自动进入原有 RL 键盘控制模式。地形控制器仅在显式设置 `CONTROL_BACKEND=terrain_qp` 时启动；两种控制器不能同时运行。

RViz 配置位于 `config/competition_mapping.rviz`，固定坐标系为 `map`，显示全局高度滤波二维地图、局部高程图、A1 模型、TF 和轨迹，不再显示全局三维地图或 LaserScan。

全局代价地图使用 ROS1 Navigation Stack 的 `costmap_2d`，由
`StaticLayer` 读取经过孤立黑格过滤的
`/competition_slam/global_costmap_map`，再由 `InflationLayer` 按 0.35 m
安全半径扩张障碍，输出
`/global_costmap/costmap/costmap`。它在建图节点启动时自动启动，不替代原始二维地图。

原始 `/competition_slam/global_height_map` 保持不变；只有没有任何 8 邻域黑格
的孤立栅格会在代价地图输入中标为未知，因此不会触发膨胀，相邻黑格仍立即膨胀。

全局二维地图话题为 `/competition_slam/global_height_map`，范围为
`x=-15～15 m、y=-4～36.5 m`。本次固定以 `map` 中的一楼地面
`z=0.0 m` 为基准，严格保留离地 `0.13～0.50 m` 的障碍点，分辨率为
`0.03 m`。

## 局部高程图

- 默认范围：机器人后方 1.5 m 到前方 3.5 m、左右各 2.5 m（x=-1.5～3.5 m，y=-2.5～2.5 m）。
- 默认三维体素大小：0.04 米；同一 XY 位置可保留多个高度层，不再压缩成单个代表高度。
- 范围内所有已观测体素持续保留，不再使用 3 秒历史超时；最多缓存 250000 个体素，机器人移动后自动删除窗口外体素。
- `intensity` 字段表示格子高度相对机器人基座的高度。
- `roughness` 字段表示格子内点云的高度离散程度。
- `source` 为 1 表示本帧更新的体素，2 表示此前累计的体素，0 为已禁用的地图补充类型。
- 节点以 `odom` 发布水平高程点云，但窗口会随机器人位置和航向移动。

RViz 中“局部高程图”默认开启，蓝色到红色表示由低到高。

## 地形控制器

当选择 `CONTROL_BACKEND=terrain_qp` 时，`competition_control` 不与
`junior_ctrl` 共用关节命令发布器。控制器使用
`/competition_slam/fastlio/odometry` 提供的已校正 `odom -> base` 姿态；雷达
`/livox/imu` 只用于角速度输入并通过 `livox_imu_link -> base` 静态 TF 转换，
避免把雷达相对机身约 45° 的安装俯仰误当成机身姿态。

控制器状态可在线查看：

```bash
rostopic echo /competition_control/ready
rostopic echo /competition_control/autonomous_step_active
rostopic echo /competition_control/step_marker
```

只运行仿真而不启动建图：

```bash
ENABLE_SLAM=0 ./auto.sh
```

启动 SLAM 但不打开 RViz：

```bash
ENABLE_RVIZ=0 ./auto.sh
```

日志位置：

- `logs/competition_livox_converter.log`
- `logs/competition_slam.log`
- `logs/competition_rviz.log`

## 在线检查

```bash
rostopic hz /clock
rostopic hz /livox/imu
rostopic hz /competition_slam/fastlio/odometry
rostopic hz /competition_slam/fastlio/cloud_registered
rostopic hz /competition_slam/fastlio/filtered_cloud
rostopic hz /competition_slam/fastlio/corrected_path
rostopic hz /competition_slam/scan
rostopic hz /competition_slam/global_height_map
rostopic hz /competition_slam/local_elevation/map
rosrun tf tf_echo odom base
rosrun tf tf_echo odom fastlio_odom
```

真值 SLAM 模式由 `state_from_gazebo` 唯一发布固定的 `map -> odom` 和实时
`odom -> base`；真值建图节点只发布校正后的里程计与点云，不重复发布这两条 TF。
地形控制器订阅校正后的 Fast-LIO 位姿和局部高程图；如果高程图未连续确认台阶，
控制器保持站立，不会盲目抬腿。检测器允许连续平台配合少量实时深度边缘观测，
并把高程世界坐标正确转换为机身坐标后再生成落脚目标。

## 时间与性能

- `/use_sim_time` 固定为 `true`，点云、IMU、里程计和 TF 均沿用仿真时间戳。
- Fast-LIO 点云和位姿虽然由同一进程依次发布，但两个 ROS 连接的回调到达顺序并无保证；真值节点会暂存先到的点云，等待同一仿真时间窗内的真值/Fast-LIO 位姿后再校正，超窗才丢弃，不再用缺失帧附近的动态 TF 勉强转换。
- 点云桥先缓存约 2 秒的稳定 IMU，再向 Fast-LIO 发送第一批雷达数据。
- Gazebo 的一帧 Livox 数据按一个瞬时扫描送入 Fast-LIO，不跨帧拼接，避免转弯时把不同姿态的侧墙混在一起。
- 官方高度滤波前使用随雷达水平位置和航向移动、但 z 固定在一楼地面的 `competition_floor_scan` 坐标系；默认出生高度为 0.6 m 时，该地面在 `odom` 中为 `floor_z=-0.6 m`。因此机身蹲伏、roll/pitch 不会改变 13～50 cm 阈值，射线原点也不会误落在世界原点。
- 二维栅格忽略含义不确定的 `inf` 无回波，只用有限最近点清理雷达到障碍之间的自由空间；墙体命中一次增加 4 份占用证据，每帧有效穿透射线只减少 1 份，兼顾墙体连续性与旧障碍清除。
- `odom -> fastlio_odom` 只在初始稳定站立时建立一次，运行期保持固定，避免停车重锚使新旧关键帧坐标不一致。
- 关节和 IMU 同时确认机器人静止时，仅锁定对外发布的 `odom -> base` 位姿，抑制退化场景下 Fast-LIO 的厘米级平移抖动；检测到运动后立即解除。该锁定不会修改 `odom -> fastlio_odom` 或历史地图坐标。
- Gazebo ODE、Livox 射线和 Fast-LIO 当前主要使用 CPU，未引入 GPU 重写。

## 上游组件

- Fast-LIO：`https://github.com/hku-mars/FAST_LIO.git`
- Livox ROS Driver：`https://github.com/Livox-SDK/livox_ros_driver.git`

各上游源码目录保留其原始许可证。
