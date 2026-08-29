#!/usr/bin/env python3

import math
import os
import threading

import rospy
from sensor_msgs.msg import Imu, JointState


FIXED_STAND_TARGETS = {
    "FR_hip_joint": 0.0,
    "FR_thigh_joint": 0.9,
    "FR_calf_joint": -1.8,
    "FL_hip_joint": 0.0,
    "FL_thigh_joint": 0.9,
    "FL_calf_joint": -1.8,
    "RR_hip_joint": 0.0,
    "RR_thigh_joint": 0.9,
    "RR_calf_joint": -1.8,
    "RL_hip_joint": 0.0,
    "RL_thigh_joint": 0.9,
    "RL_calf_joint": -1.8,
}


def joints_in_fixed_stand(names, positions, tolerance):
    measured = dict(zip(names, positions))
    if not FIXED_STAND_TARGETS.keys() <= measured.keys():
        return False
    return all(
        math.isfinite(measured[name])
        and abs(measured[name] - target) <= tolerance
        for name, target in FIXED_STAND_TARGETS.items()
    )


def joints_in_stable_stand(
    names, positions, velocities, position_tolerance, maximum_joint_speed
):
    if len(names) != len(positions) or len(names) != len(velocities):
        return False
    return joints_in_fixed_stand(names, positions, position_tolerance) and all(
        math.isfinite(velocity) and abs(velocity) <= maximum_joint_speed
        for velocity in velocities
    )


def imu_is_stationary(
    angular_velocity,
    linear_acceleration,
    maximum_angular_speed=0.05,
    gravity=9.81,
    acceleration_tolerance=1.0,
):
    angular_speed = math.sqrt(sum(value * value for value in angular_velocity))
    acceleration_norm = math.sqrt(
        sum(value * value for value in linear_acceleration)
    )
    return (
        math.isfinite(angular_speed)
        and math.isfinite(acceleration_norm)
        and angular_speed <= maximum_angular_speed
        and abs(acceleration_norm - gravity) <= acceleration_tolerance
    )


class StableStandGate:
    def __init__(self):
        self._lock = threading.Lock()
        self._joint_ok = False
        self._imu_ok = False
        self._joint_stamp = rospy.Time(0)
        self._imu_stamp = rospy.Time(0)

        self._joint_tolerance = rospy.get_param("~joint_tolerance", 0.4)
        self._maximum_joint_speed = rospy.get_param(
            "~maximum_joint_speed", 0.1
        )
        self._maximum_angular_speed = rospy.get_param(
            "~maximum_angular_speed", 0.05
        )
        self._acceleration_tolerance = rospy.get_param(
            "~acceleration_tolerance", 1.0
        )
        self._stable_duration = rospy.Duration(
            rospy.get_param("~stable_duration", 1.0)
        )
        self._maximum_message_age = rospy.Duration(
            rospy.get_param("~maximum_message_age", 0.25)
        )

        rospy.Subscriber(
            "/a1_gazebo/joint_states", JointState, self._joint_callback,
            queue_size=5,
        )
        rospy.Subscriber("/livox/imu", Imu, self._imu_callback, queue_size=20)

    def _joint_callback(self, message):
        joint_ok = joints_in_stable_stand(
            message.name,
            message.position,
            message.velocity,
            self._joint_tolerance,
            self._maximum_joint_speed,
        )
        with self._lock:
            self._joint_ok = joint_ok
            self._joint_stamp = message.header.stamp

    def _imu_callback(self, message):
        angular = message.angular_velocity
        acceleration = message.linear_acceleration
        imu_ok = imu_is_stationary(
            (angular.x, angular.y, angular.z),
            (acceleration.x, acceleration.y, acceleration.z),
            maximum_angular_speed=self._maximum_angular_speed,
            acceleration_tolerance=self._acceleration_tolerance,
        )
        with self._lock:
            self._imu_ok = imu_ok
            self._imu_stamp = message.header.stamp

    def wait(self):
        stable_since = None
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            with self._lock:
                joint_ok = self._joint_ok
                imu_ok = self._imu_ok
                joint_stamp = self._joint_stamp
                imu_stamp = self._imu_stamp

            messages_fresh = (
                not now.is_zero()
                and not joint_stamp.is_zero()
                and not imu_stamp.is_zero()
                and rospy.Duration(0) <= now - joint_stamp <= self._maximum_message_age
                and rospy.Duration(0) <= now - imu_stamp <= self._maximum_message_age
            )

            if joint_ok and imu_ok and messages_fresh:
                if stable_since is None or now < stable_since:
                    stable_since = now
                elif now - stable_since >= self._stable_duration:
                    return True
            else:
                stable_since = None

            rospy.loginfo_throttle(
                5.0,
                "SLAM 正在等待固定站姿稳定：请按 2，站稳后将自动启动建图。",
            )
            try:
                rate.sleep()
            except rospy.exceptions.ROSTimeMovedBackwardsException:
                stable_since = None
        return False


def main():
    rospy.init_node("competition_slam_stable_stand_gate")
    if not StableStandGate().wait():
        return

    rospy.loginfo(
        "固定站姿与雷达 IMU 已连续稳定，正在启动 Fast-LIO、二维激光、"
        "二维栅格和局部代价地图建图。"
    )
    mapping_truth_mode = os.environ.get("MAPPING_TRUTH_MODE", "fastlio_cloud")
    if mapping_truth_mode == "off":
        launch_file = "mapping.launch"
    elif mapping_truth_mode == "fastlio_cloud":
        launch_file = "truth_mapping.launch"
    else:
        rospy.logerr(
            "未知 MAPPING_TRUTH_MODE=%s，允许 off 或 fastlio_cloud。",
            mapping_truth_mode,
        )
        return
    rospy.loginfo("启动建图模式：%s", mapping_truth_mode)
    os.execvp("roslaunch", ["roslaunch", "competition_slam", launch_file])


if __name__ == "__main__":
    main()
