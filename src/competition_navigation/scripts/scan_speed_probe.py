#!/usr/bin/env python3

import math
import statistics
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, String


class ScanSpeedProbe:
    def __init__(self):
        self._lock = threading.Lock()
        self._latest = {}
        self._rows = []

        self._subscribe("planned", "/scan_planner/planned_speed", Float64,
                        lambda message: float(message.data))
        self._subscribe("scan", "/scan/cmd_vel", Twist, self._twist_values)
        self._subscribe("relay", "/cmd_vel", Twist, self._twist_values)
        self._subscribe("rl", "/competition_control/rl_effective_cmd_vel",
                        Twist, self._twist_values)
        self._subscribe("odom", "/competition_slam/truth/odometry",
                        Odometry, self._odom_speed)
        self._subscribe("speed_state", "/scan_planner/speed_state", String,
                        lambda message: message.data)
        self._subscribe("clearance", "/scan_planner/obstacle_clearance",
                        Float64, lambda message: float(message.data))
        self._subscribe("frozen", "/planning/execution_frozen", Bool,
                        lambda message: bool(message.data))
        self._subscribe("alignment", "/competition_control/rl_alignment_active",
                        Bool, lambda message: bool(message.data))
        self._subscribe("heading_error", "/competition_control/rl_heading_error",
                        Float64, lambda message: float(message.data))

    @staticmethod
    def _twist_values(message):
        return (float(message.linear.x), float(message.linear.y),
                float(message.angular.z))

    @staticmethod
    def _odom_speed(message):
        velocity = message.twist.twist.linear
        return math.hypot(velocity.x, velocity.y)

    def _subscribe(self, key, topic, message_type, converter):
        def callback(message):
            with self._lock:
                self._latest[key] = (time.monotonic(), converter(message))

        rospy.Subscriber(topic, message_type, callback, queue_size=100)

    def sample(self):
        now = time.monotonic()
        required = ("planned", "scan", "relay", "rl", "odom", "speed_state",
                    "clearance", "frozen", "alignment")
        with self._lock:
            if any(key not in self._latest for key in required):
                return
            snapshot = {key: self._latest[key] for key in required}
            heading_snapshot = self._latest.get("heading_error")

        if any(now - received_at > 0.25
               for received_at, _ in snapshot.values()):
            return
        heading_error = (heading_snapshot[1] if heading_snapshot is not None and
                         now - heading_snapshot[0] <= 0.25 else 0.0)

        values = {key: value for key, (_, value) in snapshot.items()}
        scan_vx, scan_vy, scan_wz = values["scan"]
        relay_vx, relay_vy, _ = values["relay"]
        rl_vx, rl_vy, _ = values["rl"]
        row = {
            "planned": values["planned"],
            "scan": math.hypot(scan_vx, scan_vy),
            "relay": math.hypot(relay_vx, relay_vy),
            "rl": math.hypot(rl_vx, rl_vy),
            "odom": values["odom"],
            "steady": (
                values["speed_state"] == "NORMAL"
                and not values["frozen"]
                and not values["alignment"]
                and values["clearance"] > 0.24
                and abs(scan_wz) < 0.10
                and abs(heading_error) < math.radians(5.0)
                and values["planned"] > 0.05
                and math.hypot(scan_vx, scan_vy) > 0.05
            ),
        }
        self._rows.append(row)

    def missing_topics(self):
        with self._lock:
            present = set(self._latest)
        expected = {
            "planned": "/scan_planner/planned_speed",
            "scan": "/scan/cmd_vel",
            "relay": "/cmd_vel",
            "rl": "/competition_control/rl_effective_cmd_vel",
            "odom": "/competition_slam/truth/odometry",
            "speed_state": "/scan_planner/speed_state",
            "clearance": "/scan_planner/obstacle_clearance",
            "frozen": "/planning/execution_frozen",
            "alignment": "/competition_control/rl_alignment_active",
            # Heading error is optional: RL only publishes it when a valid
            # global-plan heading is available.  Missing it must not hide a
            # straight-line speed sample.
        }
        return [topic for key, topic in expected.items() if key not in present]

    def report(self):
        steady = [row for row in self._rows if row["steady"]]
        print("samples: synchronized=%d steady_straight=%d" %
              (len(self._rows), len(steady)))
        missing = self.missing_topics()
        if missing:
            print("missing topics: " + ", ".join(missing))
        if not steady:
            print("No steady straight window found. Use a long, obstacle-free "
                  "straight goal and collect at least two seconds of cruise.")
            return

        print("layer                  mean    p50     p95     max")
        for key, label in (("planned", "B-spline planned"),
                           ("scan", "/scan/cmd_vel"),
                           ("relay", "/cmd_vel"),
                           ("rl", "RL effective"),
                           ("odom", "odom actual")):
            values = sorted(row[key] for row in steady)
            mean = statistics.mean(values)
            p50 = statistics.median(values)
            p95 = values[int(0.95 * (len(values) - 1))]
            print("%-22s %6.3f  %6.3f  %6.3f  %6.3f" %
                  (label, mean, p50, p95, values[-1]))

        means = {key: statistics.mean(row[key] for row in steady)
                 for key in ("planned", "scan", "relay", "rl", "odom")}

        def efficiency(numerator, denominator):
            return (means[numerator] / means[denominator]
                    if means[denominator] > 1e-6 else float("nan"))

        print("efficiency: plan=%.3f relay=%.3f rl=%.3f motion=%.3f total=%.3f" %
              (efficiency("scan", "planned"),
               efficiency("relay", "scan"),
               efficiency("rl", "relay"),
               efficiency("odom", "rl"),
               efficiency("odom", "planned")))


def main():
    rospy.init_node("scan_speed_probe")
    duration = max(2.0, float(rospy.get_param("~duration", 20.0)))
    probe = ScanSpeedProbe()
    deadline = time.monotonic() + duration
    rate = rospy.Rate(50.0)
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        probe.sample()
        rate.sleep()
    probe.report()


if __name__ == "__main__":
    main()
