#!/usr/bin/env python3

import argparse
import fcntl
import os
import pty
import select
import signal
import sys
import termios
import threading
import time
import tty

import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Joy, LaserScan, PointCloud2
from std_msgs.msg import Bool


class ControllerStartupSequence:
    def __init__(self, auto_enter_rl, auto_enter_cmd_vel=False):
        self.auto_enter_rl = auto_enter_rl
        self.auto_enter_cmd_vel = auto_enter_cmd_vel
        self.stand_sent = False
        self.rl_sent = False
        self._output_tail = ""
        self._joint_feedback_ready = False
        self._last_clock_nsec = 0
        self._physics_started_nsec = 0
        self._stand_not_before_nsec = 0
        self._recovery_used = False
        self._leveling_ready = False
        self._leveling_ready_since_nsec = 0
        self._leveling_hold_nsec = 3000000000
        # 站立命令发出后给控制器留出稳定时间；地图话题偶尔启动较慢时，
        # 不能因此永远卡在 fixed-stand 状态。
        self._stand_sent_nsec = 0
        self._cmd_vel_fallback_nsec = 12000000000

    def observe_controller_output(self, text):
        self._output_tail = (self._output_tail + text)[-512:]
        ready_text = "Gazebo joint state feedback is ready."
        if ready_text in self._output_tail:
            self._joint_feedback_ready = True
        fallen_text = "Robot appears to have fallen."
        if (
            fallen_text in self._output_tail
            and self.stand_sent
            and not self.rl_sent
            and not self._recovery_used
        ):
            self._recovery_used = True
            self.stand_sent = False
            self._stand_not_before_nsec = self._last_clock_nsec + 500000000
            self._output_tail = ""
            return b"8"
        return b""

    def observe_joint_feedback(self):
        """Gazebo 已发布基座反馈时，允许启动阶段发送站立命令。

        不能只依赖 junior_ctrl 的英文终端输出：输出可能在伪终端
        建立前已经产生，导致自动流程一直等不到“反馈就绪”字符串。
        真值里程计由 Gazebo 控制器直接发布，作为同一仿真内的可靠兜底。
        """
        self._joint_feedback_ready = True

    def observe_clock(self, stamp_nsec):
        clock_advanced = (
            self._last_clock_nsec > 0 and stamp_nsec > self._last_clock_nsec
        )
        if clock_advanced and self._physics_started_nsec == 0:
            self._physics_started_nsec = self._last_clock_nsec
            self._stand_not_before_nsec = max(
                self._stand_not_before_nsec,
                self._physics_started_nsec + 500000000,
            )
        self._last_clock_nsec = stamp_nsec
        if self._leveling_ready and self._leveling_ready_since_nsec == 0:
            self._leveling_ready_since_nsec = stamp_nsec
        if (
            self._joint_feedback_ready
            and clock_advanced
            and not self.stand_sent
            and stamp_nsec >= self._stand_not_before_nsec
        ):
            self.stand_sent = True
            self._stand_sent_nsec = stamp_nsec
            return b"2"
        return b""

    def observe_slam_ready(
        self,
        leveling_ready,
        odometry_count,
        pointcloud_count,
        point_count,
        scan_count,
        occupancy_count,
    ):
        if leveling_ready != self._leveling_ready:
            self._leveling_ready = leveling_ready
            self._leveling_ready_since_nsec = (
                self._last_clock_nsec if leveling_ready else 0
            )
        # /leveling_ready 可能比第一帧非零 /clock 先到达。若此时记录为
        # 0，后续状态不再发生变化就会永远无法满足稳定保持时间。
        if (
            leveling_ready
            and self._leveling_ready_since_nsec == 0
            and self._last_clock_nsec > 0
        ):
            self._leveling_ready_since_nsec = self._last_clock_nsec
        leveling_held_long_enough = (
            leveling_ready
            and self._leveling_ready_since_nsec > 0
            and self._last_clock_nsec
            >= self._leveling_ready_since_nsec + self._leveling_hold_nsec
        )
        # 正常路径：Fast-LIO 已完成稳定初始化，且主要地图话题已有数据。
        # 这里保留地图计数作为诊断信息，但不让某一个可选地图话题阻塞
        # RL /cmd_vel 模式切换。
        data_ready = (
            odometry_count >= 3
            and pointcloud_count >= 1
            and point_count > 0
            and scan_count >= 1
            and occupancy_count >= 1
        )
        # 兜底路径：leveling_ready 已经为真并且站立保持时间已到，最多再等
        # 12 个仿真秒。这样即使全局栅格暂时全未知，也不会导致机器人永远
        # 停在站立模式。Fast-LIO 的稳定门控仍然保留。
        fallback_ready = (
            leveling_ready
            and self._stand_sent_nsec > 0
            and self._last_clock_nsec >=
            self._stand_sent_nsec + self._leveling_hold_nsec +
            self._cmd_vel_fallback_nsec
        )
        if (
            self.auto_enter_rl
            and self.stand_sent
            and not self.rl_sent
            and leveling_held_long_enough
            and odometry_count >= 3
            and (data_ready or fallback_ready)
        ):
            self.rl_sent = True
            # Unitree RL 状态中 4 是键盘输入，6 是 ROS /cmd_vel 输入。
            # SCAN 发布 /cmd_vel 时必须进入 6，否则速度命令只会留在
            # 话题上而不会驱动 junior_ctrl。
            return b"6" if self.auto_enter_cmd_vel else b"4"
        return b""


def _as_bool(value):
    return str(value).lower() in {"1", "true", "yes", "on"}


def update_leveling_state(slam_state, ready):
    # A latched map and the latched leveling flag may arrive in either order.
    # Preserve already received valid data on the first ready=true transition;
    # clear it only when leveling is explicitly lost.
    if not ready:
        slam_state["odometry_count"] = 0
        slam_state["pointcloud_count"] = 0
        slam_state["point_count"] = 0
        slam_state["scan_count"] = 0
        slam_state["occupancy_count"] = 0
    slam_state["leveling_ready"] = ready


def run_controller(controller, auto_enter_rl, auto_enter_cmd_vel=False):
    sequence = ControllerStartupSequence(auto_enter_rl, auto_enter_cmd_vel)
    slam_state = {
        "leveling_ready": False,
        "odometry_count": 0,
        "pointcloud_count": 0,
        "point_count": 0,
        "scan_count": 0,
        "occupancy_count": 0,
    }
    master_fd, slave_fd = pty.openpty()
    pid = os.fork()
    if pid == 0:
        os.setsid()
        os.close(master_fd)
        fcntl.ioctl(slave_fd, termios.TIOCSCTTY, 0)
        os.dup2(slave_fd, 0)
        os.dup2(slave_fd, 1)
        os.dup2(slave_fd, 2)
        if slave_fd > 2:
            os.close(slave_fd)
        os.execv(controller, [controller])

    os.close(slave_fd)
    write_lock = threading.Lock()
    joy_publisher = None

    def publish_joy_command(command):
        """通过 junior_ctrl 已有的 /joy 接口切换状态，避免伪终端丢键。"""
        if joy_publisher is None:
            return
        button_index = {b"2": 1, b"4": 2, b"6": 3, b"8": 10}.get(command)
        if button_index is None:
            return
        # IOROS 的 /joy 回调是瞬时命令。若在 junior_ctrl 建立订阅前
        # 发布，ROS 非 latched 话题会直接丢帧，随后就会出现“SCAN有速度、
        # 机器人仍停在 fixed-stand”的假象。先用墙钟等待连接，不能用
        # rospy.sleep（仿真暂停时会一直阻塞），再重复发送一小段时间。
        deadline = time.monotonic() + 3.0
        while (not rospy.is_shutdown()
               and joy_publisher.get_num_connections() == 0
               and time.monotonic() < deadline):
            time.sleep(0.05)

        # 24 帧约 0.6 s，覆盖状态机的若干控制周期和一次状态切换。
        for _ in range(24):
            message = Joy()
            message.header.stamp = rospy.Time.now()
            message.axes = [0.0] * 6
            message.buttons = [0] * 11
            message.buttons[button_index] = 1
            joy_publisher.publish(message)
            time.sleep(0.025)

    def send_controller(data, message):
        if not data:
            return
        # 保留伪终端输入，同时发布 Joy；IOROS 直接订阅 /joy，模式切换不再
        # 依赖终端回显或子进程启动日志的时序。
        publish_joy_command(data)
        with write_lock:
            os.write(master_fd, data)
        sys.stdout.write(message + "\n")
        sys.stdout.flush()

    def maybe_enter_rl():
        command = sequence.observe_slam_ready(
            slam_state["leveling_ready"],
            slam_state["odometry_count"],
            slam_state["pointcloud_count"],
            slam_state["point_count"],
            slam_state["scan_count"],
            slam_state["occupancy_count"],
        )
        mode = "RL /cmd_vel 控制模式" if command == b"6" else "RL 键盘控制模式"
        send_controller(
            command,
            "[AUTO] Fast-LIO、二维激光、高程图和栅格地图均已就绪，"
            f"自动进入 {mode}。",
        )

    def odometry_callback(_message):
        slam_state["odometry_count"] += 1
        maybe_enter_rl()

    def pointcloud_callback(message):
        slam_state["pointcloud_count"] += 1
        slam_state["point_count"] = message.width * message.height
        maybe_enter_rl()

    def scan_callback(_message):
        slam_state["scan_count"] += 1
        maybe_enter_rl()

    def occupancy_callback(message):
        if message.info.width > 0 and message.info.height > 0 and message.data:
            slam_state["occupancy_count"] += 1
        maybe_enter_rl()

    def leveling_ready_callback(message):
        update_leveling_state(slam_state, message.data)
        maybe_enter_rl()

    def joint_feedback_callback(_message):
        sequence.observe_joint_feedback()

    def clock_callback(message):
        command = sequence.observe_clock(message.clock.to_nsec())
        send_controller(
            command,
            "[AUTO] Gazebo 物理已运行，自动发送 2，机器狗开始站立。",
        )

    rospy.init_node("competition_controller_autopilot", disable_signals=True)
    joy_publisher = rospy.Publisher("/joy", Joy, queue_size=1)
    odometry_subscriber = rospy.Subscriber(
        "/competition_slam/fastlio/odometry", Odometry,
        odometry_callback, queue_size=2)
    pointcloud_subscriber = rospy.Subscriber(
        "/competition_slam/local_elevation/map", PointCloud2,
        pointcloud_callback, queue_size=1)
    scan_subscriber = rospy.Subscriber(
        "/competition_slam/scan", LaserScan, scan_callback, queue_size=1)
    occupancy_subscriber = rospy.Subscriber(
        "/competition_slam/global_height_map", OccupancyGrid,
        occupancy_callback, queue_size=1)
    leveling_ready_subscriber = rospy.Subscriber(
        "/competition_slam/fastlio/leveling_ready", Bool,
        leveling_ready_callback, queue_size=1)
    # Gazebo 的真值基座反馈作为启动门控兜底，避免依赖子进程日志文本。
    joint_feedback_subscriber = rospy.Subscriber(
        "/ground_truth/base_w", Odometry,
        joint_feedback_callback, queue_size=1)
    clock_subscriber = rospy.Subscriber("/clock", Clock, clock_callback,
                                        queue_size=2)

    old_stdin = None
    if sys.stdin.isatty():
        old_stdin = termios.tcgetattr(sys.stdin.fileno())
        tty.setraw(sys.stdin.fileno())

    try:
        while not rospy.is_shutdown():
            readable = [master_fd]
            if sys.stdin.isatty():
                readable.append(sys.stdin.fileno())
            ready, _, _ = select.select(readable, [], [], 0.1)
            if master_fd in ready:
                try:
                    data = os.read(master_fd, 4096)
                except OSError:
                    break
                if not data:
                    break
                os.write(sys.stdout.fileno(), data)
                command = sequence.observe_controller_output(
                    data.decode("utf-8", errors="replace")
                )
                send_controller(
                    command,
                    "[AUTO] 检测到启动阶段跌倒，自动发送 8 复位并准备重新站立。"
                    if command == b"8"
                    else "[AUTO] 关节反馈已就绪。",
                )
            if sys.stdin.isatty() and sys.stdin.fileno() in ready:
                data = os.read(sys.stdin.fileno(), 64)
                if data:
                    if b"\x03" in data:
                        break
                    with write_lock:
                        os.write(master_fd, data)
    finally:
        odometry_subscriber.unregister()
        pointcloud_subscriber.unregister()
        scan_subscriber.unregister()
        occupancy_subscriber.unregister()
        leveling_ready_subscriber.unregister()
        joint_feedback_subscriber.unregister()
        clock_subscriber.unregister()
        if old_stdin is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_stdin)
        try:
            os.killpg(pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        _, status = os.waitpid(pid, 0)
        os.close(master_fd)
    if os.WIFEXITED(status):
        return os.WEXITSTATUS(status)
    if os.WIFSIGNALED(status):
        return 128 + os.WTERMSIG(status)
    return 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--controller", required=True)
    parser.add_argument("--auto-enter-rl", default="true")
    parser.add_argument("--auto-enter-cmd-vel", default="false")
    arguments = parser.parse_args()
    return run_controller(
        arguments.controller,
        _as_bool(arguments.auto_enter_rl),
        _as_bool(arguments.auto_enter_cmd_vel),
    )


if __name__ == "__main__":
    raise SystemExit(main())
