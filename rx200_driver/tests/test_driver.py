"""The driver's message handling: parsing /joint_states and building it.

These are the two places the driver touches the course wire contract, so
they are tested against what `project3/spec/FK_API.md` requires.
"""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.driver import (  # noqa: E402
    DriverError,
    joint_state_message,
    joint_state_targets,
    urdf_limits,
)
from rx200_driver.urdf_limits import UrdfError  # noqa: E402

ARM_JOINTS = ("waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate", "gripper")
URDF_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "urdf", "rx200.urdf")


class TestJointStateTargets(unittest.TestCase):
    def test_pairs_names_with_positions(self) -> None:
        message = {"name": ["waist", "elbow"], "position": [0.5, -0.25]}
        targets, ignored = joint_state_targets(message, ARM_JOINTS)
        self.assertEqual(targets, {"waist": 0.5, "elbow": -0.25})
        self.assertEqual(ignored, [])

    def test_reports_unknown_joints_separately(self) -> None:
        message = {"name": ["waist", "torso_lift"], "position": [0.1, 0.2]}
        targets, ignored = joint_state_targets(message, ARM_JOINTS)
        self.assertEqual(targets, {"waist": 0.1})
        self.assertEqual(ignored, ["torso_lift"])

    def test_integers_are_acceptable_numbers(self) -> None:
        targets, _ = joint_state_targets({"name": ["waist"], "position": [0]}, ARM_JOINTS)
        self.assertEqual(targets, {"waist": 0.0})
        self.assertIsInstance(targets["waist"], float)

    def test_booleans_are_not_numbers(self) -> None:
        targets, _ = joint_state_targets({"name": ["waist"], "position": [True]}, ARM_JOINTS)
        self.assertEqual(targets, {})

    def test_non_finite_positions_are_dropped(self) -> None:
        message = {"name": ["waist", "elbow", "shoulder"], "position": [float("nan"), float("inf"), 0.3]}
        targets, _ = joint_state_targets(message, ARM_JOINTS)
        self.assertEqual(targets, {"shoulder": 0.3})

    def test_short_position_list_drops_the_extra_names(self) -> None:
        message = {"name": ["waist", "elbow"], "position": [0.5]}
        targets, _ = joint_state_targets(message, ARM_JOINTS)
        self.assertEqual(targets, {"waist": 0.5})

    def test_later_duplicate_wins(self) -> None:
        message = {"name": ["waist", "waist"], "position": [0.1, 0.2]}
        targets, _ = joint_state_targets(message, ARM_JOINTS)
        self.assertEqual(targets, {"waist": 0.2})

    def test_empty_message_is_fine(self) -> None:
        targets, ignored = joint_state_targets({"name": [], "position": []}, ARM_JOINTS)
        self.assertEqual((targets, ignored), ({}, []))

    def test_malformed_messages_raise(self) -> None:
        for bad in ({}, {"name": "waist", "position": [0.0]}, {"name": ["waist"]}, [], "x", None):
            with self.assertRaises(DriverError, msg=repr(bad)):
                joint_state_targets(bad, ARM_JOINTS)

    def test_non_string_names_are_skipped(self) -> None:
        message = {"name": [7, "waist"], "position": [0.1, 0.2]}
        targets, _ = joint_state_targets(message, ARM_JOINTS)
        self.assertEqual(targets, {"waist": 0.2})


class TestJointStateMessage(unittest.TestCase):
    def test_shape_matches_the_contract(self) -> None:
        message = joint_state_message({"waist": 0.25, "elbow": -1.0}, 1700000000.5)
        self.assertEqual(message["name"], ["elbow", "waist"])
        self.assertEqual(message["position"], [-1.0, 0.25])
        self.assertEqual(message["header"]["frame_id"], "")
        self.assertEqual(message["velocity"], [])
        self.assertEqual(message["effort"], [])

    def test_stamp_fields_are_integers(self) -> None:
        """FK_API.md: stamps a runtime receives have integer sec and nanosec."""

        stamp = joint_state_message({"waist": 0.0}, 1700000000.25)["header"]["stamp"]
        self.assertIsInstance(stamp["sec"], int)
        self.assertIsInstance(stamp["nanosec"], int)
        self.assertEqual(stamp["sec"], 1700000000)
        self.assertAlmostEqual(stamp["nanosec"], 250000000, delta=2)

    def test_nanosec_stays_in_range(self) -> None:
        for offset in (0.0, 0.999999, 0.5, 0.000001):
            stamp = joint_state_message({"waist": 0.0}, 1000.0 + offset)["header"]["stamp"]
            self.assertGreaterEqual(stamp["nanosec"], 0)
            self.assertLess(stamp["nanosec"], 1_000_000_000)

    def test_names_and_positions_stay_aligned(self) -> None:
        positions = {"wrist_rotate": 0.1, "waist": 0.2, "elbow": 0.3, "shoulder": 0.4}
        message = joint_state_message(positions, 0.0)
        for name, value in zip(message["name"], message["position"]):
            self.assertEqual(positions[name], value)

    def test_empty_is_representable(self) -> None:
        message = joint_state_message({}, 0.0)
        self.assertEqual(message["name"], [])
        self.assertEqual(message["position"], [])


class TestUrdfLimits(unittest.TestCase):
    def test_reads_the_vendored_rx200(self) -> None:
        with open(URDF_PATH, encoding="utf-8") as handle:
            limits = urdf_limits(handle.read())
        # The five revolute arm joints and the two prismatic fingers have
        # limits; the continuous gripper does not, so it is absent.
        self.assertIn("shoulder", limits)
        self.assertNotIn("gripper", limits)
        self.assertAlmostEqual(limits["shoulder"].lower, -1.8849555921538759, places=9)
        self.assertAlmostEqual(limits["shoulder"].upper, 1.9722220547535925, places=9)
        self.assertAlmostEqual(limits["elbow"].upper, 1.6231562043547265, places=9)
        self.assertAlmostEqual(limits["wrist_angle"].lower, -1.7453292519943295, places=9)

    def test_rejects_rubbish(self) -> None:
        """urdf_limits surfaces the parser's own error; run() wraps it."""

        with self.assertRaises(UrdfError):
            urdf_limits("not xml at all <<<")


if __name__ == "__main__":
    unittest.main()
