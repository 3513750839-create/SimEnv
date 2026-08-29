# competition_mission_fsm

该功能包是独立的最上层任务状态机，不修改现有探索、拓扑、全局规划、SCAN、
楼层状态机或电梯控制代码。

任务顺序：

1. 等待一楼探索完成；
2. 打开一楼电梯门，导航到轿厢中心；
3. 到达后取消导航并原地转向，使头部朝向电梯门；
4. 电梯不关闭当前门，直接上升到二楼并打开二楼门；
5. 恢复二楼探索，完成后以相同流程前往三楼；
6. 三楼完成后进入电梯并返回一楼；
7. 一楼地图激活后，定点导航到 `map` 坐标 `(0, 0)`，到达后结束任务。

探索完成信号来自 `/competition_exploration/status` 中的
`当前楼层探索完成`。电梯运动由 `/call_elevator` 执行；现有
`competition_floor_state_machine` 负责根据电梯状态切换楼层地图。

启动：

```bash
source devel/setup.bash
roslaunch competition_mission_fsm mission.launch
```

状态输出：

- `/competition_mission/state`：机器可读状态名；
- `/competition_mission/status`：中文任务状态说明。
