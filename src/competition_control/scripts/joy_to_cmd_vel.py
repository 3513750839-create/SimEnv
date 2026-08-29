#!/usr/bin/env python3
"""将现有 Unitree 键盘 Joy 输入转换为 terrain_qp_controller 的 /cmd_vel。"""

import math

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy


def finite(value):
    return value if math.isfinite(value) else 0.0


class JoyToCmdVel:
    def __init__(self):
        self.linear_x_scale = rospy.get_param("~linear_x_scale", 0.6)
        self.linear_y_scale = rospy.get_param("~linear_y_scale", 0.35)
        self.angular_z_scale = rospy.get_param("~angular_z_scale", 0.9)
        self.timeout = rospy.get_param("~timeout", 0.35)
        self.repeat_rate = rospy.get_param("~repeat_rate", 20.0)
        self.last_message = rospy.Time(0)
        self.command = Twist()
        self.publisher = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber("/joy", Joy, self.callback, queue_size=5)
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / max(1.0, self.repeat_rate)), self.publish
        )

    def callback(self, message):
        axes = list(message.axes)
        def axis(index):
            return finite(axes[index]) if index < len(axes) else 0.0

        # 与原 State_RL 键盘映射保持一致：W/S 前后，A/D 横移，J/L 转向。
        self.command.linear.x = axis(1) * self.linear_x_scale
        self.command.linear.y = -axis(0) * self.linear_y_scale
        self.command.angular.z = -axis(3) * self.angular_z_scale
        self.last_message = rospy.Time.now()

    def publish(self, _event):
        command = Twist()
        if not self.last_message.is_zero() and (
            rospy.Time.now() - self.last_message
        ).to_sec() <= self.timeout:
            command = self.command
        self.publisher.publish(command)


if __name__ == "__main__":
    rospy.init_node("joy_to_cmd_vel")
    JoyToCmdVel()
    rospy.spin()
