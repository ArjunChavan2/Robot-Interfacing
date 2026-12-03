"""Lifting clear of the arm holder.

Every number here is a pose measured off a real arm with
`tools/pose.py --record` while it was moved by hand.
"""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver import holder  # noqa: E402

# The four poses captured from the real arm.
IN_HOLDER = {
    "waist": 0.0030, "shoulder": -1.8026, "elbow": 1.7238,
    "wrist_angle": 0.6531, "wrist_rotate": 0.0046, "gripper": 2.5692,
}
JUST_LIFTED = {
    "waist": 0.1000, "shoulder": -1.4012, "elbow": 1.7324,
    "wrist_angle": 0.4713, "wrist_rotate": 0.0077, "gripper": 2.5693,
}
UNFOLDED_ON_TABLE = {
    "waist": -0.1641, "shoulder": 1.7748, "elbow": -1.7363,
    "wrist_angle": -1.7693, "wrist_rotate": 0.0183, "gripper": 2.5694,
}
LIFTED_AND_ROTATED = {
    "waist": 3.2781, "shoulder": -1.9437, "elbow": 1.7390,
    "wrist_angle": -1.8164, "wrist_rotate": 0.0189, "gripper": 2.5694,
}


class TestNeedsLift(unittest.TestCase):
    def test_the_holder_pose_needs_a_lift(self) -> None:
        self.assertTrue(holder.needs_lift(IN_HOLDER))

    def test_the_measured_clearance_pose_does_not(self) -> None:
        """shoulder -1.4012 was observed to have the waist free."""

        self.assertFalse(holder.needs_lift(JUST_LIFTED))

    def test_unfolded_does_not(self) -> None:
        self.assertFalse(holder.needs_lift(UNFOLDED_ON_TABLE))

    def test_folded_back_further_than_the_holder_pose_needs_a_lift(self) -> None:
        """This pose is clear in reality but folded lower than the cradle pose.

        The course owner chose to always lift before rotating rather than
        model where the cradle sits, so this must still ask for a lift.
        """

        self.assertTrue(holder.needs_lift(LIFTED_AND_ROTATED))

    def test_an_unknown_shoulder_is_assumed_seated(self) -> None:
        self.assertTrue(holder.needs_lift({}))
        self.assertTrue(holder.needs_lift({"waist": 0.0}))

    def test_the_threshold_itself_counts_as_clear(self) -> None:
        self.assertFalse(holder.needs_lift({"shoulder": holder.SEATED_SHOULDER}))
        self.assertTrue(holder.needs_lift({"shoulder": holder.SEATED_SHOULDER - 1e-6}))


class TestIsClear(unittest.TestCase):
    def test_is_the_inverse_of_needs_lift(self) -> None:
        for pose in (IN_HOLDER, JUST_LIFTED, UNFOLDED_ON_TABLE, LIFTED_AND_ROTATED, {}):
            self.assertNotEqual(holder.needs_lift(pose), holder.is_clear(pose), repr(pose)[:40])


class TestThresholds(unittest.TestCase):
    def test_clearance_target_has_margin_over_the_measurement(self) -> None:
        """The lift aims higher than the -1.4012 that was observed to work."""

        self.assertGreater(holder.CLEAR_SHOULDER, JUST_LIFTED["shoulder"])

    def test_the_target_satisfies_the_seated_test(self) -> None:
        """Lifting to CLEAR_SHOULDER must actually clear the lock.

        If these two were ordered the other way round, the lift would
        complete and the waist would stay locked forever.
        """

        self.assertGreaterEqual(holder.CLEAR_SHOULDER, holder.SEATED_SHOULDER)
        self.assertFalse(holder.needs_lift({"shoulder": holder.CLEAR_SHOULDER}))

    def test_completion_is_judged_against_the_target_not_the_seated_line(self) -> None:
        """A lift that merely crossed out of the cradle is not finished.

        The real arm stopped at -1.4159 when completion was tested against
        SEATED_SHOULDER -- clear of the cradle, but short of the -1.30 the
        lift was aiming for, and below the -1.401 that was measured free.
        """

        barely = {"shoulder": -1.4159}
        self.assertTrue(holder.is_clear(barely))      # safe to rotate
        self.assertFalse(holder.lift_done(barely))    # but not finished lifting

    def test_the_tolerance_absorbs_steady_state_error(self) -> None:
        settled = {"shoulder": holder.CLEAR_SHOULDER - holder.LIFT_TOLERANCE / 2}
        self.assertTrue(holder.lift_done(settled))

    def test_lift_done_implies_is_clear(self) -> None:
        """Completion must never be reachable while still counted as seated."""

        self.assertGreater(holder.CLEAR_SHOULDER - holder.LIFT_TOLERANCE, holder.SEATED_SHOULDER)
        for shoulder in (holder.CLEAR_SHOULDER, holder.CLEAR_SHOULDER - holder.LIFT_TOLERANCE, 0.0, 1.5):
            pose = {"shoulder": shoulder}
            if holder.lift_done(pose):
                self.assertTrue(holder.is_clear(pose), shoulder)

    def test_an_unknown_shoulder_is_not_done(self) -> None:
        self.assertFalse(holder.lift_done({}))

    def test_the_holder_pose_is_below_the_seated_threshold(self) -> None:
        self.assertLess(IN_HOLDER["shoulder"], holder.SEATED_SHOULDER)


class TestLiftTargets(unittest.TestCase):
    def test_commands_the_lift_joint_and_nothing_else(self) -> None:
        """Raise first, then rotate: the lift must touch exactly one joint.

        Returning the whole pose here is what let the waist rotate into the
        holder during a lift on the real arm.
        """

        targets = holder.lift_targets(IN_HOLDER)
        self.assertEqual(targets, {holder.LIFT_JOINT: holder.CLEAR_SHOULDER})

    def test_does_not_mutate_the_input(self) -> None:
        original = dict(IN_HOLDER)
        holder.lift_targets(IN_HOLDER)
        self.assertEqual(IN_HOLDER, original)

    def test_works_from_an_empty_pose(self) -> None:
        self.assertEqual(holder.lift_targets({}), {"shoulder": holder.CLEAR_SHOULDER})

    def test_the_blocked_joint_is_absent_from_the_lift(self) -> None:
        """Absent, not held: write_goals leaves an un-named joint's goal alone.

        Naming it at all risks re-commanding a joint whose clamped goal is
        most of a revolution away, which is how the holder got hit.
        """

        self.assertNotIn(holder.BLOCKED_JOINT, holder.lift_targets(IN_HOLDER))


if __name__ == "__main__":
    unittest.main()
