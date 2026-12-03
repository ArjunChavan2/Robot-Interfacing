"""Goals that must be refused rather than clamped.

Both guards come from one real incident. The arm's waist was hand-parked at
4185 encoder ticks with a firmware range of 0-4095, i.e. just past the end
of its single turn. Clamping that to 4094 and commanding it made the servo
rotate nearly a full revolution in its own frame, straight through the arm
holder. Clamping a wrapped reading is worse than refusing it.
"""

from __future__ import annotations

import io
import math
import os
import sys
import unittest
from contextlib import redirect_stderr

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.arm import JOINT_BY_NAME, JointLimit  # noqa: E402
from rx200_driver.hardware import Arm, ServoState  # noqa: E402

FULL_TURN = JointLimit(-3.1416, 3.1401)


def state(joint: str, present: float) -> ServoState:
    return ServoState(
        servo=JOINT_BY_NAME[joint],
        model_name="XL430-W250",
        firmware=48,
        operating_mode=3,  # position
        hardware_error=0,
        firmware_limit=FULL_TURN,
        present=present,
    )


def arm_with(present: dict[str, float], out_of_range: dict[str, str] | None = None) -> Arm:
    arm = Arm(bus=None, port=None)  # type: ignore[arg-type]
    for joint, value in present.items():
        arm.states[joint] = state(joint, value)
        arm.limits[joint] = FULL_TURN
    arm.out_of_range.update(out_of_range or {})
    return arm


def plan(arm: Arm, goals: dict[str, float]) -> dict[str, float]:
    with redirect_stderr(io.StringIO()):
        return arm.plan_goals(goals)


class TestOutOfRangeRefusal(unittest.TestCase):
    def test_the_real_wrapped_waist_is_refused(self) -> None:
        arm = arm_with({"waist": 3.2781}, {"waist": "4185 ticks, outside 0-4095"})
        self.assertEqual(plan(arm, {"waist": 3.1401}), {})

    def test_other_joints_still_get_commanded(self) -> None:
        arm = arm_with(
            {"waist": 3.2781, "shoulder": -1.40},
            {"waist": "4185 ticks, outside 0-4095"},
        )
        planned = plan(arm, {"waist": 3.1401, "shoulder": -1.30})
        self.assertNotIn("waist", planned)
        self.assertAlmostEqual(planned["shoulder"], -1.30)

    def test_it_reports_once_not_every_cycle(self) -> None:
        arm = arm_with({"waist": 3.2781}, {"waist": "4185 ticks, outside 0-4095"})
        stderr = io.StringIO()
        with redirect_stderr(stderr):
            for _ in range(5):
                arm.plan_goals({"waist": 3.1401})
        self.assertEqual(stderr.getvalue().count("REFUSING to command waist"), 1)


class TestSingleMoveLimit(unittest.TestCase):
    def test_a_near_full_turn_goal_is_refused(self) -> None:
        """What the servo effectively did: 0.03 rad -> 3.14 rad the long way."""

        arm = arm_with({"waist": -3.1000})
        self.assertEqual(plan(arm, {"waist": 3.1401}), {})

    def test_an_ordinary_move_is_allowed(self) -> None:
        arm = arm_with({"waist": 0.0})
        self.assertAlmostEqual(plan(arm, {"waist": 1.5})["waist"], 1.5)

    def test_exactly_at_the_limit_is_allowed(self) -> None:
        arm = arm_with({"waist": 0.0})
        arm.max_single_move = 1.0
        self.assertAlmostEqual(plan(arm, {"waist": 1.0})["waist"], 1.0)

    def test_just_over_the_limit_is_refused(self) -> None:
        arm = arm_with({"waist": 0.0})
        arm.max_single_move = 1.0
        self.assertEqual(plan(arm, {"waist": 1.0001}), {})

    def test_the_default_is_half_a_turn(self) -> None:
        self.assertAlmostEqual(arm_with({"waist": 0.0}).max_single_move, math.pi)

    def test_the_clamped_goal_is_what_gets_measured(self) -> None:
        """Distance is judged after clamping, not against the raw request."""

        arm = arm_with({"waist": 3.0})
        # A wild request clamps to +3.1401, only 0.14 rad away, so it is fine.
        self.assertAlmostEqual(plan(arm, {"waist": 99.0})["waist"], 3.1401, places=4)


class TestOnlyFullTurnJointsCanWrap(unittest.TestCase):
    """Discovery must flag the waist but not the elbow.

    The elbow's range is restricted (819-3106 ticks), and the arm rests a
    little past it whenever it is folded by hand. There is no wrap boundary
    near a restricted range, so clamping is an ordinary short move and must
    stay allowed -- otherwise the driver refuses to work in the arm's normal
    resting pose.
    """

    def test_full_turn_range_is_recognised(self) -> None:
        from rx200_driver.hardware import FULL_TURN_SLACK
        from rx200_driver.arm import TICKS_PER_REV

        self.assertGreaterEqual(4095 - 0, TICKS_PER_REV - FULL_TURN_SLACK)

    def test_restricted_range_is_not(self) -> None:
        from rx200_driver.hardware import FULL_TURN_SLACK
        from rx200_driver.arm import TICKS_PER_REV

        # The elbow, as measured on the real arm.
        self.assertLess(3106 - 819, TICKS_PER_REV - FULL_TURN_SLACK)


class TestStillClampsNormally(unittest.TestCase):
    def test_in_range_goals_are_clamped_not_refused(self) -> None:
        arm = arm_with({"waist": 3.0})
        self.assertAlmostEqual(plan(arm, {"waist": 5.0})["waist"], 3.1401, places=4)

    def test_non_finite_goals_are_dropped(self) -> None:
        arm = arm_with({"waist": 0.0})
        for bad in (float("nan"), float("inf"), float("-inf")):
            self.assertEqual(plan(arm, {"waist": bad}), {})


if __name__ == "__main__":
    unittest.main()
