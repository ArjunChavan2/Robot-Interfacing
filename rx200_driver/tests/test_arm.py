"""Unit conversion, limit arithmetic and the slew limiter.

These are the calculations that decide what a real servo is told to do, so
they are tested against the values measured from the actual arm.
"""

from __future__ import annotations

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.arm import (  # noqa: E402
    CENTER_TICK,
    JOINT_BY_NAME,
    PASSIVE_JOINTS,
    RX200_JOINTS,
    JointLimit,
    SlewLimiter,
    radians_to_ticks,
    ticks_to_radians,
)


class TestTicks(unittest.TestCase):
    def test_center_is_zero(self) -> None:
        self.assertEqual(ticks_to_radians(CENTER_TICK), 0.0)
        self.assertEqual(radians_to_ticks(0.0), CENTER_TICK)

    def test_quarter_turn(self) -> None:
        self.assertAlmostEqual(ticks_to_radians(CENTER_TICK + 1024), math.pi / 2, places=9)
        self.assertEqual(radians_to_ticks(math.pi / 2), CENTER_TICK + 1024)

    def test_roundtrip_is_stable(self) -> None:
        for ticks in range(0, 4096, 37):
            self.assertEqual(radians_to_ticks(ticks_to_radians(ticks)), ticks)

    def test_matches_measured_hardware(self) -> None:
        """Values read off the real arm by tools/scan.py."""

        # ID 2 (shoulder) firmware min/max limit, in ticks, and the radians
        # the scan printed for them.
        self.assertAlmostEqual(ticks_to_radians(819), -1.8853, places=4)
        self.assertAlmostEqual(ticks_to_radians(3333), 1.9712, places=4)
        # ID 4 (elbow) upper limit.
        self.assertAlmostEqual(ticks_to_radians(3106), 1.6230, places=4)
        # ID 5 (wrist_angle) limits.
        self.assertAlmostEqual(ticks_to_radians(910), -1.7457, places=4)
        self.assertAlmostEqual(ticks_to_radians(3447), 2.1460, places=4)


class TestJointMap(unittest.TestCase):
    def test_ids_match_the_measured_bus(self) -> None:
        self.assertEqual(
            {servo.joint: servo.dxl_id for servo in RX200_JOINTS},
            {"waist": 1, "shoulder": 2, "elbow": 4, "wrist_angle": 5, "wrist_rotate": 6, "gripper": 7},
        )

    def test_shoulder_shadow_is_recorded_and_not_a_joint_of_its_own(self) -> None:
        self.assertEqual(JOINT_BY_NAME["shoulder"].shadow_ids, (3,))
        # ID 3 must never appear as a commandable joint: it mirrors ID 2.
        self.assertNotIn(3, [servo.dxl_id for servo in RX200_JOINTS])

    def test_gripper_is_not_position_commandable(self) -> None:
        self.assertFalse(JOINT_BY_NAME["gripper"].commandable)

    def test_fingers_are_passive(self) -> None:
        self.assertEqual(PASSIVE_JOINTS, {"left_finger", "right_finger"})
        for name in PASSIVE_JOINTS:
            self.assertNotIn(name, JOINT_BY_NAME)

    def test_every_joint_name_is_unique(self) -> None:
        names = [servo.joint for servo in RX200_JOINTS]
        self.assertEqual(len(names), len(set(names)))
        ids = [servo.dxl_id for servo in RX200_JOINTS]
        self.assertEqual(len(ids), len(set(ids)))


class TestJointLimit(unittest.TestCase):
    def test_clamp(self) -> None:
        limit = JointLimit(-1.0, 2.0)
        self.assertEqual(limit.clamp(0.5), 0.5)
        self.assertEqual(limit.clamp(-5.0), -1.0)
        self.assertEqual(limit.clamp(5.0), 2.0)

    def test_contains(self) -> None:
        limit = JointLimit(-1.0, 1.0)
        self.assertTrue(limit.contains(-1.0))
        self.assertTrue(limit.contains(1.0))
        self.assertFalse(limit.contains(1.0001))

    def test_intersect_is_the_tighter_of_the_two(self) -> None:
        urdf = JointLimit(-1.88496, 1.97222)
        firmware = JointLimit(-1.8853, 1.9712)
        both = firmware.intersect(urdf)
        self.assertAlmostEqual(both.lower, -1.88496, places=5)
        self.assertAlmostEqual(both.upper, 1.9712, places=4)
        # Intersection is symmetric.
        other = urdf.intersect(firmware)
        self.assertEqual((both.lower, both.upper), (other.lower, other.upper))

    def test_disjoint_limits_invert(self) -> None:
        empty = JointLimit(0.0, 1.0).intersect(JointLimit(2.0, 3.0))
        self.assertGreater(empty.lower, empty.upper)


class TestSlewLimiter(unittest.TestCase):
    def test_rejects_nonpositive_rate(self) -> None:
        for bad in (0.0, -1.0):
            with self.assertRaises(ValueError):
                SlewLimiter(bad)

    def test_first_sight_of_a_joint_adopts_the_target(self) -> None:
        limiter = SlewLimiter(1.0)
        self.assertEqual(limiter.step({"waist": 3.0}, 0.1), {"waist": 3.0})

    def test_seeded_joint_is_rate_limited(self) -> None:
        limiter = SlewLimiter(1.0)
        limiter.seed({"waist": 0.0})
        self.assertAlmostEqual(limiter.step({"waist": 3.0}, 0.1)["waist"], 0.1)
        self.assertAlmostEqual(limiter.step({"waist": 3.0}, 0.1)["waist"], 0.2)

    def test_small_moves_arrive_exactly(self) -> None:
        limiter = SlewLimiter(1.0)
        limiter.seed({"waist": 0.0})
        self.assertAlmostEqual(limiter.step({"waist": 0.05}, 0.1)["waist"], 0.05)
        self.assertTrue(limiter.at_target({"waist": 0.05}))

    def test_limits_in_both_directions(self) -> None:
        limiter = SlewLimiter(2.0)
        limiter.seed({"elbow": 0.0})
        self.assertAlmostEqual(limiter.step({"elbow": -5.0}, 0.5)["elbow"], -1.0)

    def test_converges_from_a_big_jump(self) -> None:
        """A folded arm told to go to zero must walk there, not jump."""

        limiter = SlewLimiter(0.5)
        limiter.seed({"shoulder": -1.807})
        steps = 0
        while not limiter.at_target({"shoulder": 0.0}) and steps < 1000:
            goal = limiter.step({"shoulder": 0.0}, 0.05)["shoulder"]
            self.assertLessEqual(goal, 0.0 + 1e-9)
            steps += 1
        self.assertTrue(limiter.at_target({"shoulder": 0.0}))
        # 1.807 rad at 0.5 rad/s is ~3.6 s, i.e. ~73 steps of 50 ms.
        self.assertGreater(steps, 60)
        self.assertLess(steps, 90)

    def test_zero_dt_does_not_move(self) -> None:
        limiter = SlewLimiter(1.0)
        limiter.seed({"waist": 0.0})
        self.assertEqual(limiter.step({"waist": 1.0}, 0.0)["waist"], 0.0)

    def test_negative_dt_does_not_move_backwards(self) -> None:
        limiter = SlewLimiter(1.0)
        limiter.seed({"waist": 0.0})
        self.assertEqual(limiter.step({"waist": 1.0}, -5.0)["waist"], 0.0)

    def test_goal_reports_current_state(self) -> None:
        limiter = SlewLimiter(1.0)
        self.assertIsNone(limiter.goal("waist"))
        limiter.seed({"waist": 0.25})
        self.assertEqual(limiter.goal("waist"), 0.25)


if __name__ == "__main__":
    unittest.main()
