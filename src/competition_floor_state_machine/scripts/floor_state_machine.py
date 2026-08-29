#!/usr/bin/env python3

"""Elevator-authoritative floor selector for the three-floor mapper.

The node never estimates a floor from robot odometry or z.  The generated
building control server owns the elevator state; this node only mirrors its
settled current_floor into the mapping pipeline.
"""

from __future__ import annotations

import rospy
from building_generator_interfaces.srv import GetElevatorState
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, Int32, String


class FloorStateMachine:
    def __init__(self) -> None:
        self._service_name = rospy.get_param(
            "~elevator_state_service", "/get_elevator_state"
        )
        self._elevator_id = rospy.get_param("~elevator_id", "elevator_main")
        self._poll_hz = max(0.2, float(rospy.get_param("~poll_hz", 2.0)))
        self._stable_samples_required = max(
            1, int(rospy.get_param("~stable_samples_required", 2))
        )
        self._require_robot_in_elevator = bool(
            rospy.get_param("~require_robot_in_elevator_for_floor_change", True)
        )
        self._elevator_x_min = float(rospy.get_param("~elevator_x_min", 1.65))
        self._elevator_x_max = float(rospy.get_param("~elevator_x_max", 4.05))
        self._elevator_y_min = float(rospy.get_param("~elevator_y_min", 1.25))
        self._elevator_y_max = float(rospy.get_param("~elevator_y_max", 3.95))
        self._elevator_position_margin = max(
            0.0, float(rospy.get_param("~elevator_position_margin", 0.10))
        )
        self._floor_z = [0.0, 2.6, 5.2]
        configured = rospy.get_param("~floor_z_map", self._floor_z)
        if isinstance(configured, list) and len(configured) >= 3:
            self._floor_z = [float(configured[0]), float(configured[1]), float(configured[2])]

        self._floor_pub = rospy.Publisher(
            rospy.get_param("~active_floor_topic", "/competition_slam/current_floor"),
            Int32,
            queue_size=1,
            latch=True,
        )
        self._floor_z_pub = rospy.Publisher(
            rospy.get_param(
                "~active_floor_z_topic", "/competition_slam/current_floor_z_map"
            ),
            Float64,
            queue_size=1,
            latch=True,
        )
        self._status_pub = rospy.Publisher(
            rospy.get_param("~status_topic", "/competition_slam/floor_state"),
            String,
            queue_size=1,
            latch=True,
        )
        self._moving_pub = rospy.Publisher(
            rospy.get_param(
                "~elevator_navigation_pause_topic",
                "/competition_slam/elevator_navigation_paused",
            ),
            Bool,
            queue_size=1,
            latch=True,
        )
        self._odometry_sub = rospy.Subscriber(
            rospy.get_param(
                "~odometry_topic", "/competition_slam/truth/odometry"
            ),
            Odometry,
            self._odometry_callback,
            queue_size=5,
        )
        # 不再在节点刚启动时无条件锁存 floor=0。节点若在二、三楼重启，
        # 应以电梯服务的稳定状态作为初始楼层，避免短暂启用错误地图。
        self._current_floor = None
        self._candidate_floor = None
        self._candidate_samples = 0
        self._robot_xy = None
        self._transition_armed = False
        self._awaiting_floor_activation = True
        self._last_pause_value = None
        # Fail closed until the elevator service has supplied an authoritative
        # floor and downstream map/topology consumers have had one poll cycle
        # to switch. Publishing false here used to revive a latched old-floor
        # navigation goal during startup.
        self._publish_pause(True)
        self._proxy = None

    def _odometry_callback(self, message: Odometry) -> None:
        self._robot_xy = (
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
        )

    def _robot_in_elevator(self) -> bool:
        if self._robot_xy is None:
            return False
        x, y = self._robot_xy
        margin = self._elevator_position_margin
        return (
            self._elevator_x_min - margin <= x <= self._elevator_x_max + margin
            and self._elevator_y_min - margin <= y <= self._elevator_y_max + margin
        )

    def _publish_pause(self, paused: bool) -> None:
        paused = bool(paused)
        if paused == self._last_pause_value:
            return
        self._last_pause_value = paused
        self._moving_pub.publish(Bool(data=paused))

    def _publish_floor(self, floor: int, reason: str) -> None:
        floor = max(0, min(2, int(floor)))
        self._current_floor = floor
        self._floor_pub.publish(Int32(data=floor))
        self._floor_z_pub.publish(Float64(data=self._floor_z[floor]))
        self._status_pub.publish(
            String(data="floor=%d,z=%.3f,reason=%s" % (floor, self._floor_z[floor], reason))
        )
        rospy.loginfo(
            "楼层状态机：电梯已稳定到第 %d 层，启用 map z=%.3f m 的高度滤波地图。",
            floor,
            self._floor_z[floor],
        )
        self._awaiting_floor_activation = True

    def _get_state(self):
        if self._proxy is None:
            try:
                rospy.wait_for_service(self._service_name, timeout=1.0)
                self._proxy = rospy.ServiceProxy(self._service_name, GetElevatorState)
            except (rospy.ROSException, rospy.ROSInterruptException):
                return None
        try:
            return self._proxy(self._elevator_id)
        except (rospy.ServiceException, rospy.ROSInterruptException):
            self._proxy = None
            return None

    def _step(self) -> None:
        response = self._get_state()
        if response is None:
            rospy.logwarn_throttle(
                5.0,
                "等待电梯状态服务 %s；保持已有楼层，不使用机器人 z 猜楼层。",
                self._service_name,
            )
            return
        if not response.accepted:
            rospy.logwarn_throttle(5.0, "电梯状态不可用：%s", response.message)
            return
        floor = int(response.current_floor)
        settled = response.state in ("idle", "door_open") and 0 <= floor <= 2
        robot_in_elevator = self._robot_in_elevator()
        if not settled:
            if robot_in_elevator:
                self._transition_armed = True
                self._publish_pause(True)
            elif self._current_floor is None:
                self._publish_pause(True)
            else:
                # An empty elevator may move while the robot keeps navigating
                # on its current floor; that must not pause the robot.
                self._publish_pause(False)
            self._candidate_floor = None
            self._candidate_samples = 0
            rospy.loginfo_throttle(
                3.0,
                "电梯状态为 %s，等待到站并稳定后再切换建图楼层。",
                response.state,
            )
            return
        if self._current_floor is None:
            # 首次有效响应直接作为启动楼层。这样在任意楼层重启都不会先
            # 错误发布一楼；首次初始化不要求机器人必须位于轿厢内。
            self._publish_floor(floor, "initial_elevator_state")
            self._transition_armed = False
            return
        if floor == self._current_floor:
            self._transition_armed = False
            if self._awaiting_floor_activation:
                # The floor topic is latched and was published on the previous
                # poll. Hold pause for this extra cycle so costmap, topology and
                # goal epoch consumers switch before navigation resumes.
                self._awaiting_floor_activation = False
            self._publish_pause(False)
            return
        if (self._require_robot_in_elevator and not self._transition_armed
                and not robot_in_elevator):
            rospy.logwarn_throttle(
                5.0,
                "电梯已到第 %d 层，但机器人不在轿厢且未观察到随梯运动；"
                "忽略空电梯造成的楼层切换。",
                floor + 1,
            )
            self._candidate_floor = None
            self._candidate_samples = 0
            self._publish_pause(False)
            return
        # The robot is completing a real floor transition. Keep navigation
        # canceled through stable-floor confirmation and map/epoch handover.
        self._publish_pause(True)
        if floor != self._candidate_floor:
            self._candidate_floor = floor
            self._candidate_samples = 1
            return
        self._candidate_samples += 1
        if self._candidate_samples >= self._stable_samples_required:
            self._publish_floor(floor, "elevator_%s" % response.state)
            self._candidate_floor = None
            self._candidate_samples = 0
            self._transition_armed = False

    def run(self) -> None:
        rate = rospy.Rate(self._poll_hz)
        while not rospy.is_shutdown():
            self._step()
            try:
                rate.sleep()
            except rospy.ROSTimeMovedBackwardsException:
                continue


def main() -> None:
    rospy.init_node("competition_floor_state_machine")
    FloorStateMachine().run()


if __name__ == "__main__":
    main()
