#!/usr/bin/env python3

import importlib.util
import pathlib
import unittest


SCRIPT_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "scripts"
    / "controller_autopilot.py"
)
SPEC = importlib.util.spec_from_file_location("controller_autopilot", SCRIPT_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class ControllerAutopilotTest(unittest.TestCase):
    def test_leveling_ready_does_not_erase_a_confirmed_map_delivered_first(self):
        state = {
            "leveling_ready": False,
            "odometry_count": 3,
            "pointcloud_count": 1,
            "point_count": 20,
            "scan_count": 1,
            "occupancy_count": 1,
        }

        MODULE.update_leveling_state(state, True)

        self.assertTrue(state["leveling_ready"])
        self.assertEqual(3, state["odometry_count"])
        self.assertEqual(1, state["pointcloud_count"])
        self.assertEqual(20, state["point_count"])
        self.assertEqual(1, state["scan_count"])
        self.assertEqual(1, state["occupancy_count"])

        MODULE.update_leveling_state(state, False)
        self.assertEqual(0, state["odometry_count"])
        self.assertEqual(0, state["pointcloud_count"])
        self.assertEqual(0, state["point_count"])
        self.assertEqual(0, state["scan_count"])
        self.assertEqual(0, state["occupancy_count"])

    def test_sends_stand_only_after_joint_feedback_and_clock_advance(self):
        sequence = MODULE.ControllerStartupSequence(auto_enter_rl=True)

        self.assertEqual(b"", sequence.observe_controller_output("loading\n"))
        self.assertEqual(
            b"",
            sequence.observe_controller_output(
                "[INFO] Gazebo joint state feedback is ready.\n"
            ),
        )
        self.assertEqual(b"", sequence.observe_clock(1000000000))
        self.assertEqual(b"", sequence.observe_clock(1400000000))
        self.assertEqual(b"2", sequence.observe_clock(1500000000))
        self.assertEqual(
            b"",
            sequence.observe_controller_output(
                "[INFO] Gazebo joint state feedback is ready.\n"
            ),
        )

    def test_sends_rl_only_after_stand_and_valid_fast_lio_outputs(self):
        sequence = MODULE.ControllerStartupSequence(auto_enter_rl=True)
        self.assertEqual(
            b"", sequence.observe_slam_ready(False, 0, 0, 0, 0, 0)
        )
        sequence.observe_controller_output(
            "[INFO] Gazebo joint state feedback is ready.\n"
        )
        sequence.observe_clock(1000000000)
        self.assertEqual(b"2", sequence.observe_clock(1500000000))
        self.assertEqual(
            b"", sequence.observe_slam_ready(False, 3, 3, 4, 1, 1)
        )
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 2, 3, 4, 1, 1)
        )
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 3, 4, 1, 1)
        )
        sequence.observe_clock(4499999999)
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 3, 4, 1, 1)
        )
        sequence.observe_clock(4500000000)
        self.assertEqual(
            b"4", sequence.observe_slam_ready(True, 3, 3, 4, 1, 1)
        )
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 3, 4, 1, 1)
        )

    def test_leveling_loss_restarts_the_fixed_stand_hold_period(self):
        sequence = MODULE.ControllerStartupSequence(auto_enter_rl=True)
        sequence.observe_controller_output(
            "[INFO] Gazebo joint state feedback is ready.\n"
        )
        sequence.observe_clock(1000000000)
        self.assertEqual(b"2", sequence.observe_clock(1500000000))
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 3, 4, 1, 1)
        )
        sequence.observe_clock(4000000000)
        self.assertEqual(
            b"", sequence.observe_slam_ready(False, 3, 3, 4, 1, 1)
        )
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 3, 4, 1, 1)
        )
        sequence.observe_clock(6999999999)
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 3, 4, 1, 1)
        )
        sequence.observe_clock(7000000000)
        self.assertEqual(
            b"4", sequence.observe_slam_ready(True, 3, 3, 4, 1, 1)
        )

    def test_one_confirmed_nonempty_map_is_sufficient_for_rl(self):
        sequence = MODULE.ControllerStartupSequence(auto_enter_rl=True)
        sequence.observe_controller_output(
            "[INFO] Gazebo joint state feedback is ready.\n"
        )
        sequence.observe_clock(1000000000)
        self.assertEqual(b"2", sequence.observe_clock(1500000000))
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 1, 20, 1, 1)
        )
        sequence.observe_clock(4500000000)
        self.assertEqual(
            b"4", sequence.observe_slam_ready(True, 3, 1, 20, 1, 1)
        )

    def test_does_not_enter_rl_before_scan_and_occupancy_map_exist(self):
        sequence = MODULE.ControllerStartupSequence(auto_enter_rl=True)
        sequence.observe_controller_output(
            "[INFO] Gazebo joint state feedback is ready.\n"
        )
        sequence.observe_clock(1000000000)
        self.assertEqual(b"2", sequence.observe_clock(1500000000))
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 1, 20, 0, 0)
        )
        sequence.observe_clock(4500000000)
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 1, 20, 1, 0)
        )
        self.assertEqual(
            b"4", sequence.observe_slam_ready(True, 3, 1, 20, 1, 1)
        )

    def test_slam_disabled_still_auto_stands_but_does_not_enter_rl(self):
        sequence = MODULE.ControllerStartupSequence(auto_enter_rl=False)
        self.assertEqual(
            b"",
            sequence.observe_controller_output(
                "[INFO] Gazebo joint state feedback is ready.\n"
            ),
        )
        sequence.observe_clock(1000000000)
        self.assertEqual(b"2", sequence.observe_clock(1500000000))
        self.assertEqual(
            b"", sequence.observe_slam_ready(True, 3, 3, 4, 1, 1)
        )

    def test_recovers_once_if_robot_falls_during_automatic_startup(self):
        sequence = MODULE.ControllerStartupSequence(auto_enter_rl=True)
        sequence.observe_controller_output(
            "[INFO] Gazebo joint state feedback is ready.\n"
        )
        sequence.observe_clock(1000000000)
        self.assertEqual(b"2", sequence.observe_clock(1500000000))
        self.assertEqual(
            b"8",
            sequence.observe_controller_output(
                "Robot appears to have fallen. Switching to passive/down."
            ),
        )
        self.assertEqual(b"", sequence.observe_clock(1800000000))
        self.assertEqual(b"2", sequence.observe_clock(2000000000))


if __name__ == "__main__":
    unittest.main()
