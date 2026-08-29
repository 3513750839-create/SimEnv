#!/usr/bin/env python3

"""Top-level three-floor exploration/elevator mission supervisor.

This node only orchestrates existing subsystems.  It does not change frontier
generation, topology, global planning, SCAN, gait control, elevator control,
or the elevator-authoritative floor selector.
"""

from __future__ import annotations

import math
from enum import Enum, auto
from typing import Optional

import rospy
from building_generator_interfaces.srv import CallElevator, CallElevatorRequest
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, Int32, String
from std_srvs.srv import SetBool, SetBoolRequest


def wrap_angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(sin_yaw, cos_yaw)


class State(Enum):
    WAIT_INITIAL_FLOOR = auto()
    EXPLORE_FLOOR = auto()
    OPEN_ELEVATOR = auto()
    NAVIGATE_TO_ELEVATOR = auto()
    SETTLE_BEFORE_TURN = auto()
    ALIGN_TO_DOOR = auto()
    MOVE_ELEVATOR = auto()
    WAIT_TARGET_FLOOR = auto()
    WAIT_FLOOR_ACTIVATION = auto()
    NAVIGATE_TO_ORIGIN = auto()
    MISSION_COMPLETE = auto()


class TopLevelNavigationFsm:
    def __init__(self) -> None:
        self._hz = max(2.0, float(rospy.get_param("~update_hz", 10.0)))
        self._map_frame = rospy.get_param("~map_frame", "map")
        self._elevator_id = rospy.get_param("~elevator_id", "elevator_main")
        self._elevator_x = float(rospy.get_param("~elevator_center_x", 2.76))
        self._elevator_y = float(rospy.get_param("~elevator_center_y", 2.60))
        self._elevator_goal_yaw = float(
            rospy.get_param("~elevator_goal_yaw", math.pi)
        )
        self._elevator_tolerance = max(
            0.05, float(rospy.get_param("~elevator_arrival_tolerance", 0.20))
        )
        self._door_yaw = float(rospy.get_param("~door_facing_yaw", math.pi))
        self._yaw_tolerance = max(
            0.02, float(rospy.get_param("~yaw_tolerance", 0.08))
        )
        self._yaw_stable_time = max(
            0.1, float(rospy.get_param("~yaw_stable_time", 0.60))
        )
        self._turn_kp = max(0.1, float(rospy.get_param("~turn_kp", 1.25)))
        self._turn_min_speed = max(
            0.02, float(rospy.get_param("~turn_min_speed", 0.12))
        )
        self._turn_max_speed = max(
            self._turn_min_speed,
            float(rospy.get_param("~turn_max_speed", 0.45)),
        )
        self._cancel_settle_time = max(
            0.0,
            float(rospy.get_param("~navigation_cancel_settle_time", 0.60)),
        )
        self._floor_activation_delay = max(
            0.0, float(rospy.get_param("~floor_activation_delay", 2.0))
        )
        self._service_retry_period = max(
            0.2, float(rospy.get_param("~service_retry_period", 1.0))
        )
        self._goal_republish_period = max(
            0.2, float(rospy.get_param("~goal_republish_period", 1.0))
        )
        self._complete_text = rospy.get_param(
            "~exploration_complete_text", "当前楼层探索完成"
        )
        self._completion_hold_time = max(
            0.0, float(rospy.get_param("~completion_hold_time", 0.50))
        )
        self._final_x = float(rospy.get_param("~final_goal_x", 0.0))
        self._final_y = float(rospy.get_param("~final_goal_y", 0.0))
        self._final_yaw = float(rospy.get_param("~final_goal_yaw", 0.0))
        self._final_tolerance = max(
            0.05, float(rospy.get_param("~final_arrival_tolerance", 0.20))
        )

        self._active_floor: Optional[int] = None
        self._robot_x: Optional[float] = None
        self._robot_y: Optional[float] = None
        self._robot_yaw: Optional[float] = None
        self._state = State.WAIT_INITIAL_FLOOR
        self._state_entered = rospy.Time.now()
        self._completion_seen_at: Optional[rospy.Time] = None
        self._source_floor = 0
        self._target_floor = 1
        self._completed_floors = set()
        self._last_service_attempt = rospy.Time(0)
        self._last_goal_publish = rospy.Time(0)
        self._yaw_stable_since: Optional[rospy.Time] = None
        self._frontier_enabled: Optional[bool] = None

        exploration_status_topic = rospy.get_param(
            "~exploration_status_topic", "/competition_exploration/status"
        )
        active_floor_topic = rospy.get_param(
            "~active_floor_topic", "/competition_slam/current_floor"
        )
        odometry_topic = rospy.get_param(
            "~odometry_topic", "/competition_slam/truth/odometry"
        )
        manual_goal_topic = rospy.get_param(
            "~manual_goal_topic", "/competition_exploration/manual_goal_proposal"
        )
        cancel_goal_topic = rospy.get_param(
            "~cancel_goal_topic", "/competition_exploration/cancel_goal"
        )
        nbv_cancel_topic = rospy.get_param(
            "~nbv_cancel_topic", "/competition_exploration/nbv_goal_cancel"
        )
        cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel")
        status_topic = rospy.get_param(
            "~status_topic", "/competition_mission/status"
        )
        state_topic = rospy.get_param(
            "~state_topic", "/competition_mission/state"
        )

        self._goal_pub = rospy.Publisher(
            manual_goal_topic, PoseStamped, queue_size=1, latch=False
        )
        self._cancel_pub = rospy.Publisher(
            cancel_goal_topic, Empty, queue_size=2, latch=False
        )
        self._nbv_cancel_pub = rospy.Publisher(
            nbv_cancel_topic, Empty, queue_size=2, latch=False
        )
        self._cmd_vel_pub = rospy.Publisher(
            cmd_vel_topic, Twist, queue_size=2, latch=False
        )
        self._status_pub = rospy.Publisher(
            status_topic, String, queue_size=1, latch=True
        )
        self._state_pub = rospy.Publisher(
            state_topic, String, queue_size=1, latch=True
        )

        # Subscribe to the latched floor before the latched exploration status
        # so a supervisor started after exploration can still associate the
        # completion message with the correct floor.
        rospy.Subscriber(
            active_floor_topic, Int32, self._floor_callback, queue_size=5
        )
        rospy.Subscriber(odometry_topic, Odometry, self._odometry_callback, queue_size=10)
        rospy.Subscriber(
            exploration_status_topic,
            String,
            self._exploration_status_callback,
            queue_size=5,
        )

        self._frontier_service_name = rospy.get_param(
            "~frontier_enable_service",
            "/competition_frontier_explorer/set_enabled",
        )
        self._elevator_service_name = rospy.get_param(
            "~call_elevator_service", "/call_elevator"
        )
        self._frontier_proxy = rospy.ServiceProxy(
            self._frontier_service_name, SetBool, persistent=False
        )
        self._elevator_proxy = rospy.ServiceProxy(
            self._elevator_service_name, CallElevator, persistent=False
        )

        self._timer = rospy.Timer(rospy.Duration(1.0 / self._hz), self._step)
        self._publish_state("等待楼层状态机确认一楼")

    def _transition(self, state: State, status: str) -> None:
        if self._state == state:
            return
        self._state = state
        self._state_entered = rospy.Time.now()
        self._last_service_attempt = rospy.Time(0)
        self._last_goal_publish = rospy.Time(0)
        self._yaw_stable_since = None
        self._state_pub.publish(String(data=state.name))
        self._status_pub.publish(String(data=status))
        rospy.loginfo("顶层导航状态机：%s", status)

    def _publish_state(self, status: str) -> None:
        self._state_pub.publish(String(data=self._state.name))
        self._status_pub.publish(String(data=status))
        rospy.loginfo("顶层导航状态机：%s", status)

    def _floor_callback(self, message: Int32) -> None:
        floor = max(0, min(2, int(message.data)))
        if self._active_floor != floor:
            self._active_floor = floor
            self._completion_seen_at = None
            rospy.loginfo("顶层导航状态机：确认当前为第 %d 层。", floor + 1)

    def _odometry_callback(self, message: Odometry) -> None:
        pose = message.pose.pose
        self._robot_x = float(pose.position.x)
        self._robot_y = float(pose.position.y)
        q = pose.orientation
        self._robot_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def _exploration_status_callback(self, message: String) -> None:
        if (
            self._state in (State.WAIT_INITIAL_FLOOR, State.EXPLORE_FLOOR)
            and self._active_floor is not None
            and self._active_floor not in self._completed_floors
            and self._complete_text in message.data
        ):
            if self._completion_seen_at is None:
                self._completion_seen_at = rospy.Time.now()
                rospy.loginfo(
                    "顶层导航状态机：收到第 %d 层探索完成信号。",
                    int(self._active_floor) + 1,
                )

    def _set_frontier_enabled(self, enabled: bool) -> bool:
        if self._frontier_enabled == enabled:
            return True
        try:
            response = self._frontier_proxy(SetBoolRequest(data=enabled))
        except (rospy.ServiceException, rospy.ROSException) as exc:
            rospy.logwarn_throttle(
                3.0, "调用 Frontier 启停服务失败：%s", str(exc)
            )
            return False
        if not response.success:
            rospy.logwarn_throttle(3.0, "Frontier 启停被拒绝：%s", response.message)
            return False
        self._frontier_enabled = enabled
        return True

    def _cancel_navigation(self) -> None:
        self._nbv_cancel_pub.publish(Empty())
        self._cancel_pub.publish(Empty())

    def _publish_zero_velocity(self) -> None:
        self._cmd_vel_pub.publish(Twist())

    def _call_elevator(self, target_floor: int) -> bool:
        request = CallElevatorRequest(
            elevator_id=self._elevator_id,
            target_floor=int(target_floor),
            open_doors=True,
        )
        try:
            response = self._elevator_proxy(request)
        except (rospy.ServiceException, rospy.ROSException) as exc:
            rospy.logwarn_throttle(3.0, "调用电梯服务失败：%s", str(exc))
            return False
        if not response.accepted:
            rospy.logwarn_throttle(3.0, "电梯请求被拒绝：%s", response.message)
            return False
        rospy.loginfo(
            "电梯请求成功：目标第 %d 层，状态=%s。",
            int(target_floor) + 1,
            response.state,
        )
        return True

    def _pose_available(self) -> bool:
        return (
            self._robot_x is not None
            and self._robot_y is not None
            and self._robot_yaw is not None
        )

    def _distance_to(self, x: float, y: float) -> float:
        if self._robot_x is None or self._robot_y is None:
            return math.inf
        return math.hypot(self._robot_x - x, self._robot_y - y)

    def _make_goal(self, x: float, y: float, yaw: float) -> PoseStamped:
        goal = PoseStamped()
        goal.header.frame_id = self._map_frame
        goal.header.stamp = rospy.Time.now()
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.orientation.z = math.sin(0.5 * yaw)
        goal.pose.orientation.w = math.cos(0.5 * yaw)
        return goal

    def _publish_goal_if_due(self, x: float, y: float, yaw: float) -> None:
        now = rospy.Time.now()
        if (
            self._last_goal_publish.is_zero()
            or (now - self._last_goal_publish).to_sec()
            >= self._goal_republish_period
        ):
            self._goal_pub.publish(self._make_goal(x, y, yaw))
            self._last_goal_publish = now

    def _service_attempt_due(self) -> bool:
        now = rospy.Time.now()
        if self._last_service_attempt.is_zero() or (
            now - self._last_service_attempt
        ).to_sec() >= self._service_retry_period:
            self._last_service_attempt = now
            return True
        return False

    def _begin_floor_transfer(self) -> None:
        assert self._active_floor is not None
        self._source_floor = self._active_floor
        self._target_floor = 0 if self._source_floor == 2 else self._source_floor + 1
        self._completed_floors.add(self._source_floor)
        self._completion_seen_at = None
        self._cancel_navigation()
        self._transition(
            State.OPEN_ELEVATOR,
            "第 %d 层探索完成：暂停探索并打开本层电梯门"
            % (self._source_floor + 1),
        )

    def _step(self, _event) -> None:
        now = rospy.Time.now()

        if self._state == State.WAIT_INITIAL_FLOOR:
            if self._active_floor == 0:
                if self._set_frontier_enabled(True):
                    self._transition(State.EXPLORE_FLOOR, "开始一楼自主探索")
            elif self._active_floor is not None:
                rospy.logwarn_throttle(
                    5.0,
                    "任务必须从一楼开始，当前楼层为 %d。",
                    self._active_floor + 1,
                )
            return

        if self._state == State.EXPLORE_FLOOR:
            if self._completion_seen_at is not None and (
                now - self._completion_seen_at
            ).to_sec() >= self._completion_hold_time:
                if self._set_frontier_enabled(False):
                    self._begin_floor_transfer()
            return

        if self._state == State.OPEN_ELEVATOR:
            self._cancel_navigation()
            if self._service_attempt_due() and self._call_elevator(self._source_floor):
                self._transition(
                    State.NAVIGATE_TO_ELEVATOR,
                    "第 %d 层电梯门已打开，导航到轿厢中心"
                    % (self._source_floor + 1),
                )
            return

        if self._state == State.NAVIGATE_TO_ELEVATOR:
            self._publish_goal_if_due(
                self._elevator_x, self._elevator_y, self._elevator_goal_yaw
            )
            if self._distance_to(self._elevator_x, self._elevator_y) <= self._elevator_tolerance:
                self._cancel_navigation()
                self._publish_zero_velocity()
                self._transition(
                    State.SETTLE_BEFORE_TURN,
                    "已到达轿厢内部中心，取消路径并准备原地转向",
                )
            return

        if self._state == State.SETTLE_BEFORE_TURN:
            self._cancel_navigation()
            self._publish_zero_velocity()
            if (now - self._state_entered).to_sec() >= self._cancel_settle_time:
                self._transition(State.ALIGN_TO_DOOR, "原地转向，头部对准电梯门")
            return

        if self._state == State.ALIGN_TO_DOOR:
            # Keep existing planners cancelled while this supervisor owns
            # cmd_vel for the in-place alignment inside the elevator car.
            self._cancel_navigation()
            if not self._pose_available():
                self._publish_zero_velocity()
                return
            error = wrap_angle(self._door_yaw - float(self._robot_yaw))
            if abs(error) <= self._yaw_tolerance:
                self._publish_zero_velocity()
                if self._yaw_stable_since is None:
                    self._yaw_stable_since = now
                elif (now - self._yaw_stable_since).to_sec() >= self._yaw_stable_time:
                    self._transition(
                        State.MOVE_ELEVATOR,
                        "头部已对准电梯门，电梯直接前往第 %d 层并开门"
                        % (self._target_floor + 1),
                    )
                return
            self._yaw_stable_since = None
            speed = max(
                self._turn_min_speed,
                min(self._turn_max_speed, self._turn_kp * abs(error)),
            )
            command = Twist()
            command.angular.z = math.copysign(speed, error)
            self._cmd_vel_pub.publish(command)
            return

        if self._state == State.MOVE_ELEVATOR:
            self._publish_zero_velocity()
            if self._service_attempt_due() and self._call_elevator(self._target_floor):
                self._transition(
                    State.WAIT_TARGET_FLOOR,
                    "电梯已执行移动，等待楼层状态机确认第 %d 层"
                    % (self._target_floor + 1),
                )
            return

        if self._state == State.WAIT_TARGET_FLOOR:
            self._publish_zero_velocity()
            if self._active_floor == self._target_floor:
                self._transition(
                    State.WAIT_FLOOR_ACTIVATION,
                    "第 %d 层已确认，等待地图和代价地图切换"
                    % (self._target_floor + 1),
                )
            return

        if self._state == State.WAIT_FLOOR_ACTIVATION:
            self._publish_zero_velocity()
            if (now - self._state_entered).to_sec() < self._floor_activation_delay:
                return
            if self._target_floor == 0 and 2 in self._completed_floors:
                self._transition(
                    State.NAVIGATE_TO_ORIGIN,
                    "三楼任务完成并返回一楼：定点导航到 map 原点",
                )
            elif self._set_frontier_enabled(True):
                self._transition(
                    State.EXPLORE_FLOOR,
                    "恢复第 %d 层自主探索" % (self._target_floor + 1),
                )
            return

        if self._state == State.NAVIGATE_TO_ORIGIN:
            self._publish_goal_if_due(self._final_x, self._final_y, self._final_yaw)
            if self._distance_to(self._final_x, self._final_y) <= self._final_tolerance:
                self._cancel_navigation()
                self._publish_zero_velocity()
                self._transition(
                    State.MISSION_COMPLETE,
                    "三层探索与回程完成：机器人已到达一楼 map 原点",
                )
            return

        if self._state == State.MISSION_COMPLETE:
            self._publish_zero_velocity()


def main() -> None:
    rospy.init_node("competition_top_level_navigation_fsm")
    TopLevelNavigationFsm()
    rospy.spin()


if __name__ == "__main__":
    main()
