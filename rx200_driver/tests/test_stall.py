"""Stall detection.

The numbers in these tests are the ones the real arm produced: a waist
restrained by its cable harness pulled +72 % to +77 % of maximum torque
while frozen roughly 0.18 rad short of its goal, and reported no error.
A joint merely holding itself up against gravity must not trip this.
"""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.stall import StallMonitor  # noqa: E402


class TestStallMonitor(unittest.TestCase):
    def setUp(self) -> None:
        self.monitor = StallMonitor(load_percent=40.0, seconds=1.0)

    def _feed(self, cycles: int, position: float, load: float, goal: float, dt: float = 0.25) -> list[str]:
        stalled: list[str] = []
        for _ in range(cycles):
            stalled = self.monitor.update({"waist": position}, {"waist": load}, {"waist": goal}, dt)
        return stalled

    def test_the_real_observed_stall_trips(self) -> None:
        self.assertEqual(self._feed(6, 0.1212, 72.4, 0.2985), ["waist"])

    def test_it_takes_the_configured_time(self) -> None:
        # First update only establishes a previous position, so it cannot
        # conclude anything yet; after that it needs a full second.
        self.assertEqual(self._feed(1, 0.1212, 72.4, 0.2985), [])
        self.assertEqual(self._feed(3, 0.1212, 72.4, 0.2985), [])
        self.assertEqual(self._feed(2, 0.1212, 72.4, 0.2985), ["waist"])

    def test_negative_load_stalls_too(self) -> None:
        """The arm jammed symmetrically: -76.9 % going the other way."""

        self.assertEqual(self._feed(6, -0.1074, -76.9, -0.2969), ["waist"])

    def test_holding_against_gravity_is_not_a_stall(self) -> None:
        """A loaded joint that has arrived is just holding its weight."""

        self.assertEqual(self._feed(20, 0.5, 65.0, 0.5), [])

    def test_a_moving_joint_is_not_stalled(self) -> None:
        stalled: list[str] = []
        position = 0.0
        for _ in range(20):
            position += 0.02  # well above still_epsilon
            stalled = self.monitor.update(
                {"waist": position}, {"waist": 70.0}, {"waist": 5.0}, 0.25
            )
        self.assertEqual(stalled, [])

    def test_low_load_is_not_a_stall_even_when_stuck_short(self) -> None:
        """P-only control leaves steady-state error; that alone is normal."""

        self.assertEqual(self._feed(20, 0.10, 8.0, 0.30), [])

    def test_recovery_clears_the_timer(self) -> None:
        self._feed(3, 0.1212, 72.4, 0.2985)
        # Load drops away: the accumulated time must be forgotten.
        self.assertEqual(self._feed(1, 0.1212, 2.0, 0.2985), [])
        self.assertEqual(self._feed(3, 0.1212, 72.4, 0.2985), [])

    def test_reset_forgets_everything(self) -> None:
        self._feed(4, 0.1212, 72.4, 0.2985)
        self.monitor.reset()
        self.assertEqual(self._feed(2, 0.1212, 72.4, 0.2985), [])

    def test_reset_one_joint_only(self) -> None:
        monitor = StallMonitor(load_percent=40.0, seconds=0.5)
        for _ in range(5):
            monitor.update(
                {"a": 0.0, "b": 0.0}, {"a": 80.0, "b": 80.0}, {"a": 1.0, "b": 1.0}, 0.25
            )
        monitor.reset("a")
        stalled = monitor.update(
            {"a": 0.0, "b": 0.0}, {"a": 80.0, "b": 80.0}, {"a": 1.0, "b": 1.0}, 0.25
        )
        self.assertEqual(stalled, ["b"])

    def test_joints_without_a_goal_are_ignored(self) -> None:
        stalled = self.monitor.update({"waist": 0.0}, {"waist": 90.0}, {}, 0.25)
        self.assertEqual(stalled, [])

    def test_joints_without_a_position_are_ignored(self) -> None:
        stalled = self.monitor.update({}, {"waist": 90.0}, {"waist": 1.0}, 0.25)
        self.assertEqual(stalled, [])

    def test_threshold_is_inclusive(self) -> None:
        self.assertEqual(self._feed(6, 0.0, 40.0, 1.0), ["waist"])
        self.monitor.reset()
        self.assertEqual(self._feed(6, 0.0, 39.9, 1.0), [])

    def test_multiple_joints_report_together(self) -> None:
        monitor = StallMonitor(load_percent=40.0, seconds=0.5)
        stalled: list[str] = []
        for _ in range(5):
            stalled = monitor.update(
                {"shoulder": 0.0, "elbow": 0.0},
                {"shoulder": 70.0, "elbow": 80.0},
                {"shoulder": 1.0, "elbow": 1.0},
                0.25,
            )
        self.assertEqual(sorted(stalled), ["elbow", "shoulder"])


if __name__ == "__main__":
    unittest.main()
