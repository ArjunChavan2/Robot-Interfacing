"""Pose recording: still-detection and held-pose grouping."""

from __future__ import annotations

import importlib.util
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def _load_pose_module():
    """tools/ is not a package, so load the script by path."""

    path = os.path.join(ROOT, "tools", "pose.py")
    spec = importlib.util.spec_from_file_location("_pose_tool", path)
    assert spec and spec.loader
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


pose_tool = _load_pose_module()
JOINTS = ["waist", "shoulder", "elbow"]


def sample(waist: float = 0.0, shoulder: float = 0.0, elbow: float = 0.0) -> dict[str, float]:
    return {"waist": waist, "shoulder": shoulder, "elbow": elbow}


class TestSpread(unittest.TestCase):
    def test_zero_for_identical_samples(self) -> None:
        self.assertEqual(pose_tool.spread([sample(), sample()], JOINTS), 0.0)

    def test_is_the_worst_joint(self) -> None:
        samples = [sample(0.0, 0.0, 0.0), sample(0.01, 0.5, 0.0)]
        self.assertAlmostEqual(pose_tool.spread(samples, JOINTS), 0.5)

    def test_empty_is_zero(self) -> None:
        self.assertEqual(pose_tool.spread([], JOINTS), 0.0)

    def test_ignores_absent_joints(self) -> None:
        self.assertEqual(pose_tool.spread([{"waist": 1.0}], JOINTS), 0.0)


class TestMeanPose(unittest.TestCase):
    def test_averages_each_joint(self) -> None:
        samples = [sample(0.0, 1.0), sample(1.0, 3.0)]
        mean = pose_tool.mean_pose(samples, JOINTS)
        self.assertAlmostEqual(mean["waist"], 0.5)
        self.assertAlmostEqual(mean["shoulder"], 2.0)

    def test_skips_joints_with_no_data(self) -> None:
        self.assertEqual(pose_tool.mean_pose([{"waist": 1.0}], JOINTS), {"waist": 1.0})


class TestSettleTracker(unittest.TestCase):
    def test_one_long_hold_is_reported(self) -> None:
        tracker = pose_tool.SettleTracker(JOINTS)
        for i in range(20):
            tracker.add(i * 0.2, sample(0.5, -1.0, 0.25))
        held = tracker.finish()
        self.assertEqual(len(held), 1)
        _, duration, pose = held[0]
        self.assertAlmostEqual(duration, 3.8, places=6)
        self.assertAlmostEqual(pose["waist"], 0.5)

    def test_a_brief_pause_is_not_a_held_pose(self) -> None:
        tracker = pose_tool.SettleTracker(JOINTS)
        # Three samples at 0.2 s = 0.4 s, well under SETTLE_SECONDS.
        for i in range(3):
            tracker.add(i * 0.2, sample(0.5))
        tracker.add(0.8, sample(3.0))
        self.assertEqual(tracker.finish(), [])

    def test_two_holds_separated_by_a_move(self) -> None:
        tracker = pose_tool.SettleTracker(JOINTS)
        t = 0.0
        for _ in range(10):
            tracker.add(t, sample(0.0, -1.8, 1.7))
            t += 0.2
        for _ in range(10):  # the move
            tracker.add(t, sample(0.0, -1.8 + 0.3 * _, 1.7))
            t += 0.2
        for _ in range(10):
            tracker.add(t, sample(-0.16, 1.77, -1.73))
            t += 0.2
        held = tracker.finish()
        self.assertGreaterEqual(len(held), 2)
        self.assertAlmostEqual(held[0][2]["shoulder"], -1.8, places=4)
        self.assertAlmostEqual(held[-1][2]["shoulder"], 1.77, places=4)

    def test_noise_within_epsilon_still_counts_as_held(self) -> None:
        tracker = pose_tool.SettleTracker(JOINTS)
        for i in range(20):
            jitter = 0.001 if i % 2 else -0.001
            tracker.add(i * 0.2, sample(0.5 + jitter, -1.0, 0.25))
        self.assertEqual(len(tracker.finish()), 1)

    def test_empty_recording(self) -> None:
        self.assertEqual(pose_tool.SettleTracker(JOINTS).finish(), [])


class TestFormatPose(unittest.TestCase):
    def test_radians_by_default(self) -> None:
        text = pose_tool.format_pose(sample(0.5), JOINTS)
        self.assertIn("waist=+0.5000", text)

    def test_degrees_when_asked(self) -> None:
        text = pose_tool.format_pose({"waist": 3.141592653589793}, ["waist"], degrees=True)
        self.assertIn("waist=+180.0000", text)

    def test_keeps_the_given_joint_order(self) -> None:
        text = pose_tool.format_pose(sample(1.0, 2.0, 3.0), ["elbow", "waist"])
        self.assertTrue(text.startswith("elbow="))
        self.assertNotIn("shoulder", text)


if __name__ == "__main__":
    unittest.main()
