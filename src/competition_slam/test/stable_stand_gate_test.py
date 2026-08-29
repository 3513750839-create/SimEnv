#!/usr/bin/env python3

import importlib.util
import math
import pathlib
import unittest


SCRIPT_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "scripts"
    / "start_mapping_when_stable.py"
)

SPEC = importlib.util.spec_from_file_location("stable_stand_gate", SCRIPT_PATH)
GATE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(GATE)


class StableStandGateTest(unittest.TestCase):
    def test_accepts_fixed_stand_joint_targets(self):
        names = list(GATE.FIXED_STAND_TARGETS)
        positions = [GATE.FIXED_STAND_TARGETS[name] for name in names]
        self.assertTrue(GATE.joints_in_fixed_stand(names, positions, 0.15))

    def test_rejects_missing_or_folded_joints(self):
        names = list(GATE.FIXED_STAND_TARGETS)
        positions = [GATE.FIXED_STAND_TARGETS[name] for name in names]
        self.assertFalse(GATE.joints_in_fixed_stand(names[:-1], positions[:-1], 0.15))
        positions[names.index("FL_calf_joint")] = 0.0
        self.assertFalse(GATE.joints_in_fixed_stand(names, positions, 0.15))

    def test_accepts_loaded_stand_only_after_joint_motion_settles(self):
        names = list(GATE.FIXED_STAND_TARGETS)
        positions = [GATE.FIXED_STAND_TARGETS[name] for name in names]
        positions[names.index("FR_calf_joint")] += 0.362
        settled_velocities = [0.06] * len(names)
        moving_velocities = [0.06] * len(names)
        moving_velocities[names.index("FL_calf_joint")] = 0.25

        self.assertTrue(
            GATE.joints_in_stable_stand(
                names, positions, settled_velocities, 0.4, 0.1
            )
        )
        self.assertFalse(
            GATE.joints_in_stable_stand(
                names, positions, moving_velocities, 0.4, 0.1
            )
        )

    def test_rejects_fast_transition_even_at_exact_joint_targets(self):
        names = list(GATE.FIXED_STAND_TARGETS)
        positions = [GATE.FIXED_STAND_TARGETS[name] for name in names]
        velocities = [0.0] * len(names)
        velocities[0] = 0.5

        self.assertFalse(
            GATE.joints_in_stable_stand(
                names, positions, velocities, 0.4, 0.1
            )
        )

    def test_requires_low_rotation_and_gravity_sized_acceleration(self):
        self.assertTrue(
            GATE.imu_is_stationary((0.01, -0.01, 0.0), (-6.9, 0.0, 6.9))
        )
        self.assertFalse(
            GATE.imu_is_stationary((0.2, 0.0, 0.0), (-6.9, 0.0, 6.9))
        )
        self.assertFalse(
            GATE.imu_is_stationary((0.0, 0.0, 0.0), (0.0, 0.0, 2.0))
        )


if __name__ == "__main__":
    unittest.main()
