# 固定楼层高度滤波设计

## 目标

全局二维高度滤波地图统一使用 `map` 坐标系，并以显式参数
`floor_z=0.0` 作为一楼地面高度。障碍物判断固定为：

```text
relative_z = point.z - floor_z
0.10 < relative_z <= 0.50
```

## 数据流

Livox `PointCloud2` 按消息仿真时间戳转换到 `map`。二维栅格的射线空闲
更新保持不变，但只有满足上述高度范围的终点才能写入黑色障碍栅格。

## 删除的行为

- 不读取 `base` 或 `base_link` 高度。
- 不使用 `ground_z_` 动态地面。
- 不使用 `base_height_above_ground`。
- 不在 `[0.0, 2.6, 5.2]` 中选择最近楼层。
- 不增加楼层切换话题或状态机。

## 参数

- `target_frame=map`
- `floor_z=0.0`
- `minimum_relative_height=0.10`，严格下界
- `maximum_relative_height=0.50`，包含上界

## 验证

单元测试覆盖下界、范围内部、上界、上界之外、二楼点不会被一楼地图接收；
启动文件测试覆盖两个建图入口使用相同参数；最后编译并运行全部
`competition_slam` 测试。
