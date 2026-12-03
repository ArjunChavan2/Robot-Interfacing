"""Teach mode must publish only in-limit positions.

A real arm can rest outside a joint's limit: soft position limits constrain
goals, not where gravity and a human hand leave the arm. This lab arm's
elbow rests at +1.7257 rad with an upper limit of +1.6230 -- 0.1027 rad
outside it -- when folded in its sleep pose.

`project3/spec/FK_API.md` says a runtime "will only receive revolute and
prismatic positions within their limits", and that forward kinematics MUST
NOT clamp. So an out-of-limit measured position must be clamped by the
publisher, not handed to the runtime.
"""

from __future__ import annotations

import io
import os
import sys
import unittest
from contextlib import redirect_stderr

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.arm import JointLimit  # noqa: E402
from rx200_driver.driver import DriverConfig, TeachDriver  # noqa: E402

# The real measured values and limits from the lab arm.
RESTING = {
    "waist": 0.0031,
    "shoulder": -1.8070,
    "elbow": 1.7257,
    "wrist_angle": 0.6796,
    "wrist_rotate": 0.0046,
    "gripper": 2.5694,
}
LIMITS = {
    "waist": JointLimit(-3.1416, 3.1401),
    "shoulder": JointLimit(-1.8850, 1.9712),
    "elbow": JointLimit(-1.8850, 1.6230),
    "wrist_angle": JointLimit(-1.7453, 2.1460),
    "wrist_rotate": JointLimit(-3.1416, 3.1401),
    "gripper": JointLimit(-3.1416, 3.1401),
}


class FakeArm:
    def __init__(self, limits: dict[str, JointLimit]) -> None:
        self.limits = limits


def teacher(limits: dict[str, JointLimit] | None = None) -> TeachDriver:
    return TeachDriver(FakeArm(limits if limits is not None else LIMITS), None, DriverConfig())


class TestPublishable(unittest.TestCase):
    def test_clamps_the_real_out_of_limit_elbow(self) -> None:
        with redirect_stderr(io.StringIO()):
            out = teacher().publishable(dict(RESTING))
        self.assertAlmostEqual(out["elbow"], 1.6230, places=4)

    def test_every_published_value_is_inside_its_limit(self) -> None:
        with redirect_stderr(io.StringIO()):
            out = teacher().publishable(dict(RESTING))
        for joint, value in out.items():
            self.assertTrue(LIMITS[joint].contains(value), f"{joint}={value}")

    def test_in_limit_values_pass_through_untouched(self) -> None:
        with redirect_stderr(io.StringIO()):
            out = teacher().publishable(dict(RESTING))
        for joint in ("waist", "shoulder", "wrist_angle", "wrist_rotate"):
            self.assertEqual(out[joint], RESTING[joint])

    def test_it_says_so_once_per_joint(self) -> None:
        driver = teacher()
        stderr = io.StringIO()
        with redirect_stderr(stderr):
            driver.publishable(dict(RESTING))
            driver.publishable(dict(RESTING))
            driver.publishable(dict(RESTING))
        self.assertEqual(stderr.getvalue().count("elbow rests at"), 1)

    def test_a_joint_without_a_known_limit_passes_through(self) -> None:
        with redirect_stderr(io.StringIO()):
            out = teacher({}).publishable({"mystery": 99.0})
        self.assertEqual(out["mystery"], 99.0)

    def test_clamps_below_the_lower_limit_too(self) -> None:
        with redirect_stderr(io.StringIO()):
            out = teacher().publishable({"shoulder": -2.5})
        self.assertAlmostEqual(out["shoulder"], -1.8850, places=4)

    def test_empty_input_is_empty_output(self) -> None:
        self.assertEqual(teacher().publishable({}), {})


if __name__ == "__main__":
    unittest.main()
