# competition_exploration

本包包含两套互斥的自主探索入口：

- `explore.launch`：当前工程的 Frontier + 路径收益策略；
- `explore_lite_baseline.launch`：未经修改的 ROS1 `explore_lite` 决策器，
  用于验证基础二维自主探索闭环和提供对比实验 Baseline。

## 自研 Frontier + NBV

默认执行链路：

```text
/global_costmap/.../costmap
  -> Frontier检测与聚类
  -> 多Anchor安全观测点生成
  -> 机器人零代价连通域过滤（簇至少保留一个严格可达观测点）
  -> 已有拓扑Region标注与探索状态机过滤
  -> Cost-aware A*可达性验证
  -> TARE式Local/Global层次候选池选择
  -> Raycasting信息增益与路径代价评价
  -> 目标保持/切换
  -> /move_base_simple/goal
  -> SCAN
```

主要调试话题：

| 话题 | 内容 |
|---|---|
| `/competition_exploration/frontiers` | 严格可达Frontier边界Marker |
| `/competition_exploration/raw_frontier_clusters` | 几何检测产生的原始Frontier簇，仅用于诊断 |
| `/competition_exploration/frontier_clusters` | 至少含一个零代价连通观测点的Frontier簇 |
| `/competition_exploration/viewpoint_candidates` | footprint安全且严格可达的候选观测点 |
| `/competition_exploration/region_filtered_viewpoint_candidates` | 上层状态机实际放行给NBV的候选点 |
| `/competition_exploration/region_state` | FREE/ROOM_LOCKED/TOPOLOGY_HOLD、Region与Epoch |
| `/competition_exploration/region_state_markers` | RViz中的区域状态文字和已完成房间标记 |
| `/competition_exploration/path_utility` | 已评价候选、最佳NBV、评分和路径 |
| `/competition_exploration/best_information_path` | 当前最佳信息路径 |
| `/competition_exploration/path_utility_status` | 实时效用、目标投入距离及抢占门槛分解 |
| `/competition_exploration/exploration_mode` | LOCAL/GLOBAL/ROOM_INTERNAL模式、局部收益和目标Region |

当前 NBV V2 的候选评分为：

```text
U = 1.00 GoalGain + 0.15 PathGain - 0.45 PathLength
    - 0.50 Turn - 0.35 Clearance - 0.35 Repeat - 0.30 ReverseOverlap
```

在原NBV之前增加TARE式层次选择。机器人周围真实A*路径长度5m内仍有足够
有效收益时进入`LOCAL_EXPLORE`，远端候选不参与当轮竞争；Local耗尽后，
`FREE_EXPLORE`按拓扑Region的剩余收益、路径距离和重访代价进入
`GLOBAL_RELOCATE`，`ROOM_LOCKED`则只在房间内部执行
`ROOM_INTERNAL_RELOCATE`。Local模式使用5.5m退出滞回，并加入运动方向连续
奖励与90度以上反向目标代价；这些都是偏好项，不替代安全与可达性检查。

目标抢占与候选评分分开处理。当前使用 Receding-Horizon NBV 交接：每个
0.5秒周期都从机器人当前位姿重新规划活动目标的剩余路径和挑战路径，只给
当前分支前方1.2m（最多2.5秒）软承诺。承诺代价会随前缀执行逐渐衰减，
机器人不会因为已经走得更远反而越来越难更换目标。新路径按照起步方向分为
`Smooth`、`Normal`和`Disruptive`，净优势门槛分别为0.10/0.25/0.55，
连续确认分别需要2/2/3轮；不再叠加独立的多秒硬保持。同向Smooth分支只
承担20%的端点距离跳变代价，普通转向承担60%，大角度切换承担完整代价。

```text
A = Unew_future - Ucurrent_remaining
    + 合格候选/方向连续/当前目标耗尽奖励
    - 目标跳变代价 - 近期反向重走代价 - 前缀承诺代价
```

同一个挑战分支需要连续新鲜评价，避免地图单轮抖动触发切换。强优势分支可
提前越过软承诺，但仍至少观察两轮；当前路径失效、层次候选池改变等安全或
约束事件立即重选。机器人沿途已经看见未知区域后，活动目标的实时信息收益
可以自然下降；EMA只用于估计完成度，不会给当前效用设置虚假下限。同一
Frontier上1.5m内移动的采样点共享挑战证据，活动目标平滑总增益低于
0.25m²且存在其他有效分支时立即释放，不要求先到达几何终点。

密集候选的120秒评价缓存仅用于预筛选。任何挑战目标在参与抢占和累计证据
前，都必须按当前机器人位姿、当前地图和近期实际轨迹重新计算；旧缓存评分
不能直接与实时活动目标比较。真实切换后，刚放弃的目标簇进入10秒返回冷却，
避免两个远目标互相利用旧评分形成A/B乒乓；安全失效切换不受冷却限制。

RViz 的最佳路径标签中，`Back` 表示候选路径与机器人近期实际轨迹的
反向重叠长度，`Turn0` 表示新路径起步方向相对当前朝向的角度；`RH`
显示前缀承诺进度、承诺代价和新分支净优势/门槛。状态话题同时发布连续
证据、目标跳变、折返代价和当前目标完成度。
## 区域探索状态机

状态机不重复分割地图，直接消费 `competition_topology` 已发布的
`RegionLabelMap + RegionGraph`：

```text
FREE_EXPLORE
  -> 当前NBV策略，排除已完成ROOM中的探索目标
  -> 连续3轮确认机器人进入未完成ROOM
ROOM_LOCKED
  -> viewpoint_region_id与target_region_id都必须等于锁定房间
  -> 连续5轮满足无有效Frontier、无候选、无可行路径、低剩余收益
  -> 标记ROOM完成并返回FREE_EXPLORE
TOPOLOGY_HOLD
  -> 区域标注缺失/不一致时暂停产生新NBV，不猜测跨区目标
```

每次进入房间、完成房间或拓扑保持状态变化都会递增 `constraint_epoch`。
该Epoch和Region会一路传到 `GoalProposal` 和目标仲裁器；旧Epoch的导航目标
会被硬撤销，因此 `retain_active_goal_without_successor` 不会绕过房间约束。
房间完成只禁止把该房间继续作为探索目标，不禁止全局路径经过该区域。

## COMMON-SB V1 分段结构边界

`common_segmented_boundary_node`是独立的只读识别节点：在当前COMMON外扩
2m的ROI内将未标注Unknown视为拟自由，从COMMON种子做连通域分析，并只
保留有原始Occupied支撑的墙段。其他区域标签只用于阻止BFS串区；门洞切割
严格沿用`TopologyPortal.start/end`，不再从RegionLabelMap接缝推断。

RViz中`common_sb_virtual_support`为黄色拟自由支撑，
`common_sb_structural_segments`为紫色有效墙段；内部障碍、拓扑切割和短噪声
分别以红色系显示。该节点不订阅候选、不发布候选，也不参与CCW或目标选择；
NBV直接订阅`clustered_viewpoint_candidates`。旧闭环、虚拟封口、沿边排序和
旧Marker话题均已从构建与启动链移除，避免历史策略继续影响导航。

直接运行 `./auto.sh` 默认启动自研探索。临时仅做手工定点导航时使用：

```bash
ENABLE_FRONTIER_EXPLORATION=false \
PUBLISH_EXPLORATION_GOALS=false \
./auto.sh
```

## explore_lite Baseline

安装官方 ROS Noetic 包：

```bash
sudo apt-get install ros-noetic-explore-lite
```

先按正常方式启动仿真、SLAM 和导航，但不要启动工程自带探索器：

```bash
./auto.sh
```

确认机器人已站立、当前楼层代价地图有数据后，在另一个终端启动：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch competition_exploration explore_lite_baseline.launch
```

数据链路为：

```text
/global_costmap/costmap/costmap
  -> building ROI map filter
  -> explore_lite
  -> /move_base action
  -> explore_lite_move_base_adapter
  -> /move_base_simple/goal
  -> cost-aware A* -> SCAN -> /cmd_vel
```

`explore_lite` 的 Frontier RViz Marker 位于：

```text
/explore_lite_baseline/frontiers
```

原始全局代价地图还包含出生平台和室外地面；直接输入会让原版算法优先追逐
建筑外部的大 Frontier。因此 Baseline 在输入侧把建筑范围之外标成障碍，
同时保留出生点到主入口的窄通行带，但不修改 `explore_lite` 的 Frontier
检测、评分、黑名单或目标管理逻辑。

检查目标和 Action 状态：

```bash
rostopic echo /move_base_simple/goal
rostopic echo /move_base/status
```

停止 Baseline：

```bash
rosnode kill /explore_lite_baseline /explore_lite_move_base_adapter \
  /explore_lite_map_filter
```

不要同时设置 `ENABLE_FRONTIER_EXPLORATION=true`；两套探索策略同时运行会
竞争 `/move_base_simple/goal`。当前 Baseline 只验证单层探索，不负责电梯换层。
