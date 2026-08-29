#!/usr/bin/env python3

import pathlib
import unittest


AUTO_PATH = pathlib.Path(__file__).resolve().parents[3] / "auto.sh"
GAZEBO_LAUNCH_PATH = (
    AUTO_PATH.parent / "src" / "unitree_guide" / "unitree_guide" /
    "unitree_guide" / "launch" / "multi_floor_gazeboSim.launch"
)


class AutoSlamIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.script = AUTO_PATH.read_text(encoding="utf-8")

    def test_slam_is_enabled_by_default_and_can_be_disabled(self):
        self.assertIn('ENABLE_SLAM="$(as_ros_bool "${ENABLE_SLAM:-1}")"', self.script)
        self.assertIn('if [ "$ENABLE_SLAM" = "true" ]; then', self.script)

    def test_rviz_defaults_to_slam_setting_and_uses_package_launcher(self):
        self.assertIn(
            'ENABLE_RVIZ="$(as_ros_bool "${ENABLE_RVIZ:-$ENABLE_SLAM}")"',
            self.script,
        )
        robot_ready = self.script.index("wait_for_robot_spawn")
        rviz_branch = self.script.index(
            'if [ "$ENABLE_RVIZ" = "true" ]; then', robot_ready
        )
        rviz_launcher = self.script.index(
            'competition_slam/scripts/start_rviz.sh', rviz_branch
        )
        slam_branch = self.script.index(
            'if [ "$ENABLE_SLAM" = "true" ]; then', rviz_launcher
        )
        self.assertLess(robot_ready, rviz_branch)
        self.assertLess(rviz_branch, rviz_launcher)
        self.assertLess(rviz_launcher, slam_branch)

    def test_rviz_pid_is_owned_by_startup_cleanup(self):
        self.assertIn('RVIZ_PID=""', self.script)
        self.assertIn('kill "$RVIZ_PID"', self.script)
        self.assertIn('logs/competition_rviz.pid', self.script)

    def test_starts_fast_lio_mapping_after_stable_stand_gate(self):
        self.assertIn(
            'rosrun competition_slam start_mapping_when_stable.py', self.script
        )
        self.assertIn('logs/competition_slam.log', self.script)

    def test_controller_uses_automatic_stand_and_mapping_ready_proxy(self):
        self.assertIn(
            'rosrun competition_slam controller_autopilot.py', self.script
        )
        self.assertIn('--auto-enter-rl "$ENABLE_SLAM"', self.script)

    def test_legacy_rl_keyboard_controller_is_the_default_backend(self):
        self.assertIn(
            'CONTROL_BACKEND="${CONTROL_BACKEND:-legacy_rl}"', self.script
        )
        self.assertIn("run_junior_ctrl", self.script)
        self.assertIn("CONTROL_BACKEND=terrain_qp", self.script)
        self.assertIn("termios", (
            AUTO_PATH.parent / "src" / "unitree_guide" /
            "unitree_guide" / "unitree_guide" / "scripts" /
            "keyboard_teleop.py"
        ).read_text(encoding="utf-8"))

    def test_controller_waits_for_complete_mapping_chain(self):
        controller = (
            AUTO_PATH.parent
            / "src"
            / "competition_slam"
            / "scripts"
            / "controller_autopilot.py"
        ).read_text(encoding="utf-8")
        self.assertIn('"/competition_slam/local_elevation/map", PointCloud2',
                      controller)
        self.assertIn('"/competition_slam/scan", LaserScan', controller)
        self.assertIn(
            '"/competition_slam/global_height_map", OccupancyGrid', controller
        )

    def test_slam_converter_never_uses_ground_truth_and_keeps_point_one_meter(self):
        self.assertIn('_laser_blind:=0.1', self.script)
        self.assertIn('_min_angle:=-90', self.script)
        self.assertIn('_max_angle:=90', self.script)
        self.assertIn('_use_ground_truth_odom:=false', self.script)

    def test_startup_does_not_launch_cartographer(self):
        self.assertNotIn('roslaunch competition_slam cartographer_2d.launch', self.script)

    def test_truth_slam_enables_spawn_referenced_gazebo_tf(self):
        self.assertIn('GAZEBO_REFEREE_ODOM="true"', self.script)
        self.assertIn(
            'enable_referee_odom:="$GAZEBO_REFEREE_ODOM"', self.script
        )

    def test_truth_mapping_mode_is_explicit_and_selects_truth_launch(self):
        self.assertIn(
            'MAPPING_TRUTH_MODE="${MAPPING_TRUTH_MODE:-fastlio_cloud}"',
            self.script,
        )
        self.assertIn('fastlio_cloud)', self.script)
        mapping_gate = (
            AUTO_PATH.parent / "src" / "competition_slam" /
            "scripts" / "start_mapping_when_stable.py"
        ).read_text(encoding="utf-8")
        self.assertIn('truth_mapping.launch', mapping_gate)
        self.assertIn(
            'os.environ.get("MAPPING_TRUTH_MODE", "fastlio_cloud")',
            mapping_gate,
        )

    def test_referee_odom_uses_spawned_base_as_origin_and_orientation(self):
        gazebo_launch = GAZEBO_LAUNCH_PATH.read_text(encoding="utf-8")
        self.assertIn(
            'args="$(arg robot_x) $(arg robot_y) $(arg robot_z) '
            '$(arg robot_yaw) 0 0"',
            gazebo_launch,
        )
        self.assertIn(
            'COMPETITION_FLOOR_Z_IN_ODOM="$(python3 -c', self.script
        )

    def test_startup_cleans_project_slam_and_rviz_children(self):
        self.assertIn('devel/lib/competition_slam', self.script)
        self.assertIn('competition_mapping.rviz', self.script)
        self.assertIn('rosnode cleanup', self.script)

    def test_building_control_opens_main_entrance_before_controller(self):
        building_branch = self.script.index(
            'if [ "$START_BUILDING_CONTROL" = "1" ]; then'
        )
        open_call = self.script.index(
            'competition_slam/scripts/open_main_entrance.sh', building_branch
        )
        building_branch_end = self.script.index("\nfi", open_call)
        controller_branch = self.script.index(
            'if [ "$START_CONTROLLER" = "1" ]; then', building_branch_end
        )

        self.assertLess(building_branch, open_call)
        self.assertLess(open_call, building_branch_end)
        self.assertLess(building_branch_end, controller_branch)


if __name__ == "__main__":
    unittest.main()
