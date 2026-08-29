# competition_topology

该功能包当前采用“纯门洞检测 + 独立区域构建”两层结构。

门洞检测器只回答一个问题：原始占据栅格中是否存在由两段真实墙体形成的
自由缺口。它不再判断窄通道、主入口、室外、出生区域、Virtual Region、
Internal Portal 或房间语义。

## 门洞检测

输入严格分为 `FREE / OCCUPIED / UNKNOWN` 三态。只有 `OCCUPIED` 能提供
墙体证据，`UNKNOWN` 既不是墙，也不是门洞中的自由空间。

确认门洞需要同时满足：

- 缺口净宽位于 `minimum_gate_width` 和 `maximum_doorway_width` 之间；
- 缺口两端分别沿墙方向观察到不少于 `minimum_wall_length` 的连续墙段；
- 两侧墙段方向一致、近似共线，并具有足够高的线性延展率；
- 缺口穿过完整墙体厚度，内部自由、未知和占据比例满足配置要求；
- 开口厚度不超过 `maximum_wall_thickness`，因此窄走廊内部横截面不会成为门。

强几何证据允许单帧直接确认。门洞短暂漏检时继续保留，连续超过
`gate_maximum_missed_updates` 次才删除，遵循“确认快、删除慢”。

## 区域构建

Region Builder 只消费稳定门洞。当前验证阶段将所有稳定门洞作为切割线，对
已知自由空间做 Flood Fill，并继续发布 Region 地图、结构化图和 RViz 标记。
门洞检测器本身不知道一扇门最终是否应该成为探索区域边界；以后改变区域策略
时不需要修改门洞几何检测。

区域名称由出生种子和门洞拓扑共同计算：机器人出生坐标所在区域为 `ROOT`；
从 `ROOT` 通过确认门洞到达的主入口侧区域强制为 `COMMON`；其他区域的唯一
邻接区域数等于 1 时为 `ROOM`，大于 1 时为 `COMMON`。没有门洞连接证据的
孤立区域暂时按 `COMMON` 发布。RViz 中区域名称统一显示为红色，区域之间的
连接线显示为灰色，并额外显示 `BIRTH / ROOT` 出生点标记。

## 启动

```bash
source devel/setup.bash
roslaunch competition_topology topology.launch
```

`auto.sh` 在启用 SLAM 时默认启动该节点；可通过
`ENABLE_TOPOLOGY_MAP=false ./auto.sh` 单独关闭。

## 输出

| 话题 | 类型 | 内容 |
|---|---|---|
| `/competition_topology/floor_N/region_map` | `nav_msgs/OccupancyGrid` | 门洞切割后的区域编号显示图 |
| `/competition_topology/floor_N/gateways` | `geometry_msgs/PoseArray` | 稳定门洞中心和法向 |
| `/competition_topology/floor_N/region_labels` | `competition_topology/RegionLabelMap` | 完整 `int32` Region ID 标签图 |
| `/competition_topology/floor_N/region_graph` | `competition_topology/RegionGraph` | Real Region、Doorway Portal 和拓扑边 |
| `/competition_topology/markers` | `visualization_msgs/MarkerArray` | 彩色区域、红色门洞和连接线 |
| `/competition_topology/status` | `std_msgs/String` | 门洞、短暂漏检门洞和区域数量 |

配置集中在 `config/topology.yaml`。检测使用 SLAM 发布的未膨胀全局栅格地图，
避免导航 inflation 改变实际门宽和墙体位置。

## 当前边界

- 候选提取针对项目当前的轴对齐建筑栅格；地图原点旋转不影响世界坐标发布，
  但任意角度斜墙尚未进入候选生成。
- 完全关闭的门在二维占据地图中等同于连续墙，只有观察到自由门洞后才能识别。
- 两侧各 `2.0 m` 是当前宁缺毋滥的强确认阈值；若在线地图真实门洞漏检，优先
  增加“强共线证据下的短墙确认档”，不放松 UNKNOWN 和墙角约束。
