# Gazebo 真值位姿约束 Fast-LIO 点云建图设计

## 目标

新增一条可独立启动的建图链路：使用 Gazebo 中 `a1_gazebo::base` 的真实位姿替代 Fast-LIO 的漂移位姿，但继续使用 Fast-LIO 输出的已处理点云。原有 Fast-LIO 位姿、TF 和地图链路保留不变，便于与真值地图并行对比。

该功能只用于仿真误差分析和地图质量验证，不代表真实机器人可用的定位算法。

## 现有数据源

- `/Odometry_gazebo`：`state_from_gazebo` 根据 `/gazebo/link_states` 发布的真实基座位姿，坐标为 `odom -> base`。
- `/competition_slam/fastlio/raw_odometry`：Fast-LIO 原始里程计，坐标为 Fast-LIO 自己的世界帧到 IMU。
- `/competition_slam/fastlio/cloud_registered`：Fast-LIO 已注册点云，点坐标位于 Fast-LIO 世界帧。
- TF：机器人模型提供 `base` 与 `livox_imu_link` 的静态外参。

## 数据流

```text
/Odometry_gazebo ----------------------┐
                                       │
/fastlio/raw_odometry + TF(imu->base) ─┤ 真值/ Fast-LIO 对齐
                                       │
/fastlio/cloud_registered -------------┘
                 ↓
        truth_from_fastlio 点云变换
                 ↓
      体素累积 /competition_slam/truth/map
```

每帧点云计算：

```text
T_truth_from_fastlio
  = T_truth_from_base × inverse(T_fastlio_from_base)
p_truth = T_truth_from_fastlio × p_fastlio
```

其中 `T_fastlio_from_base` 使用 Fast-LIO 原始位姿和 `livox_imu_link -> base` 外参组合得到；真值位姿直接来自 `/Odometry_gazebo`。点云和两路位姿使用仿真时间戳，超过时间容差的消息丢弃，不使用墙钟补偿。

## 新增组件

### 1. 真值位姿点云适配/地图节点

新增 `gazebo_truth_pose_mapping_node`，职责如下：

- 订阅 Gazebo 真值里程计、Fast-LIO 原始里程计和注册点云；
- 通过 TF 查询雷达与基座外参；
- 对齐真值位姿与 Fast-LIO 世界帧；
- 将点云转换到真值 `odom` 坐标系；
- 使用固定体素大小累积并发布真值地图；
- 发布真值里程计到 `/competition_slam/truth/odometry`；
- 不发布 `map -> odom` 或 `odom -> base`，避免和原有节点形成重复 TF。

### 2. 独立启动文件

新增 `truth_mapping.launch`，启动：

- Livox 消息桥接；
- Fast-LIO 前端；
- 真值地图节点。

该启动文件不启动原有 `odometry_frame_adapter_node` 和 `voxel_map_accumulator_node`，所以真值链路不会抢占原有 TF 或地图话题。原有 `mapping.launch` 保持不变。

### 3. 一键脚本开关

在 `auto.sh` 中增加可选模式：

```bash
MAPPING_TRUTH_MODE=off              # 默认，保持原有建图
MAPPING_TRUTH_MODE=fastlio_cloud    # 启动真值位姿 + Fast-LIO 点云建图
```

开关只选择新增启动文件，不删除或修改原有算法实现。

## 坐标系与话题约束

- 真值地图和真值里程计使用 `odom` 坐标系；
- 真值地图发布到 `/competition_slam/truth/map`；
- 真值里程计发布到 `/competition_slam/truth/odometry`；
- 节点不发布与原有节点同名的 TF；
- 点云最小距离继续限制为 0.1 m；
- 所有时间计算统一使用 `/clock` 仿真时间。

## 异常处理

- `/Odometry_gazebo` 未发布：真值节点等待，不发布伪造位姿；
- TF 外参不可用：丢弃当前点云并限流报警；
- 位姿或点云时间差超过 `maximum_message_age`：丢弃当前帧；
- 时间回退：清空短期同步缓存，不使用旧位姿；
- Gazebo 真值链路异常不影响原有 Fast-LIO 链路。

## 验证

1. 编译新增节点和现有 `competition_slam`；
2. 单元测试验证 SE(3) 对齐、时间容差、点云最小距离和体素累积；
3. 启动真值模式后确认 `/competition_slam/truth/map` 连续增长；
4. 确认原有 `/competition_slam/fastlio/map` 仍可独立发布；
5. 在 RViz 中同时显示两张地图，对比墙体重影和角度误差。
