"""The shipped wave choreography must be valid *and* safe for a real arm.

A choreography is the one place where somebody hand-writes joint angles that
a motor will then be driven to, so it gets checked on three counts:

1. it satisfies the FSM document rules in `project3/spec/FK_API.md`;
2. every position is inside the joint's URDF limit, so the driver never has
   to clamp a setpoint into the envelope; and
3. the shoulder stays clear of the arm holder in every single state, so the
   choreography can never drive the arm back down into its own cradle --
   which is where a blocked waist stalls at 70 %+ torque.
"""

from __future__ import annotations

import json
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from rx200_driver import holder  # noqa: E402
from rx200_driver.arm import JOINT_BY_NAME  # noqa: E402
from rx200_driver.driver import urdf_limits  # noqa: E402

FSM_PATH = os.path.join(ROOT, "fsm", "rx200_wave.json")
URDF_PATH = os.path.join(ROOT, "urdf", "rx200.urdf")


def load_fsm() -> dict:
    with open(FSM_PATH, encoding="utf-8") as handle:
        return json.load(handle)


def load_limits() -> dict:
    with open(URDF_PATH, encoding="utf-8") as handle:
        return urdf_limits(handle.read())


class TestDocumentValidity(unittest.TestCase):
    """The rules FK_API.md lists for a valid FSM document."""

    def setUp(self) -> None:
        self.fsm = load_fsm()
        self.states = self.fsm["states"]
        self.by_name = {s["name"]: s for s in self.states}

    def test_has_at_least_one_state(self) -> None:
        self.assertGreaterEqual(len(self.states), 1)

    def test_state_names_are_unique(self) -> None:
        names = [s["name"] for s in self.states]
        self.assertEqual(len(names), len(set(names)))

    def test_initial_state_resolves(self) -> None:
        self.assertIn(self.fsm["initial_state"], self.by_name)

    def test_transition_names_unique_within_each_state(self) -> None:
        for state in self.states:
            names = [t["name"] for t in state["transitions"]]
            self.assertEqual(len(names), len(set(names)), state["name"])

    def test_every_next_state_resolves(self) -> None:
        for state in self.states:
            for transition in state["transitions"]:
                self.assertIn(transition["next_state"], self.by_name,
                              f"{state['name']} -> {transition['name']}")

    def test_on_arrival_names_one_of_the_states_own_transitions(self) -> None:
        for state in self.states:
            if "on_arrival" not in state:
                continue
            own = {t["name"] for t in state["transitions"]}
            self.assertIn(state["on_arrival"], own, state["name"])

    def test_epsilon_is_non_negative(self) -> None:
        for state in self.states:
            self.assertGreaterEqual(state["epsilon"], 0, state["name"])

    def test_epsilon_is_reachable_on_real_hardware(self) -> None:
        """Tight tolerances deadlock a choreography driven closed-loop.

        When the arm itself publishes `/joint_states`, the FSM's arrival test
        is measured on hardware. Position control is P-only, so a loaded
        joint parks 0.04-0.06 rad short of its goal and stays there. With
        the original epsilon of 0.03 the FSM sat in `home` indefinitely and
        the arm never waved at all. Anything below the observed steady-state
        error is unreachable, not merely strict.
        """

        for state in self.states:
            self.assertGreaterEqual(
                state["epsilon"], 0.08,
                f"{state['name']}: epsilon {state['epsilon']} is tighter than the arm's "
                "steady-state error, so the FSM would never leave this state",
            )

    def test_targets_are_well_formed(self) -> None:
        for state in self.states:
            target = state["target"]
            self.assertEqual(len(target["joint_names"]), len(target["positions"]), state["name"])
            for value in target["positions"]:
                self.assertIsInstance(value, (int, float))
                self.assertNotIsInstance(value, bool)


class TestSafeForTheRealArm(unittest.TestCase):
    def setUp(self) -> None:
        self.states = load_fsm()["states"]
        self.limits = load_limits()

    def test_every_named_joint_exists_on_the_arm(self) -> None:
        for state in self.states:
            for joint in state["target"]["joint_names"]:
                self.assertIn(joint, JOINT_BY_NAME, f"{state['name']}: {joint}")

    def test_every_joint_is_commandable(self) -> None:
        """No point choreographing the gripper: it runs in PWM mode."""

        for state in self.states:
            for joint in state["target"]["joint_names"]:
                self.assertTrue(JOINT_BY_NAME[joint].commandable, f"{state['name']}: {joint}")

    def test_every_position_is_inside_its_urdf_limit(self) -> None:
        for state in self.states:
            target = state["target"]
            for joint, value in zip(target["joint_names"], target["positions"]):
                limit = self.limits.get(joint)
                if limit is None:  # continuous joint, no limit to honour
                    continue
                self.assertTrue(
                    limit.contains(value),
                    f"{state['name']}: {joint}={value} outside {limit}",
                )

    def test_the_shoulder_is_clear_of_the_holder_in_every_state(self) -> None:
        """The choreography must never fold the arm back into its cradle."""

        for state in self.states:
            target = state["target"]
            positions = dict(zip(target["joint_names"], target["positions"]))
            self.assertFalse(
                holder.needs_lift(positions),
                f"{state['name']}: shoulder={positions.get('shoulder')} is in the holder",
            )

    def test_the_shoulder_has_real_margin_not_just_the_threshold(self) -> None:
        """Clear by the lift target, not merely past the seated line."""

        for state in self.states:
            positions = dict(zip(state["target"]["joint_names"], state["target"]["positions"]))
            self.assertGreaterEqual(
                positions["shoulder"], holder.CLEAR_SHOULDER,
                f"{state['name']} is clear but with no margin",
            )

    def test_all_five_arm_joints_are_named_in_every_state(self) -> None:
        """Be explicit.

        A joint a /joint_states message does not name is taken to be at 0,
        so leaving joints out of a choreography invites a surprise.
        """

        expected = {"waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate"}
        for state in self.states:
            self.assertEqual(set(state["target"]["joint_names"]), expected, state["name"])

    def test_consecutive_states_do_not_demand_huge_jumps(self) -> None:
        """No single transition should ask for more than half a turn."""

        by_name = {s["name"]: s for s in self.states}
        for state in self.states:
            here = dict(zip(state["target"]["joint_names"], state["target"]["positions"]))
            for transition in state["transitions"]:
                there_state = by_name[transition["next_state"]]
                there = dict(zip(there_state["target"]["joint_names"],
                                 there_state["target"]["positions"]))
                for joint, value in here.items():
                    if joint in there:
                        self.assertLess(
                            abs(there[joint] - value), 3.14159,
                            f"{state['name']} -> {there_state['name']}: {joint}",
                        )


class TestItActuallyWaves(unittest.TestCase):
    def setUp(self) -> None:
        self.fsm = load_fsm()
        self.by_name = {s["name"]: s for s in self.fsm["states"]}

    def _wave_poses(self) -> tuple[dict[str, float], dict[str, float]]:
        left = dict(zip(self.by_name["wave_left"]["target"]["joint_names"],
                        self.by_name["wave_left"]["target"]["positions"]))
        right = dict(zip(self.by_name["wave_right"]["target"]["joint_names"],
                         self.by_name["wave_right"]["target"]["positions"]))
        return left, right

    def test_the_wave_moves_the_whole_arm_not_just_the_wrist(self) -> None:
        """A wrist-only wave is barely visible on a real arm."""

        left, right = self._wave_poses()
        differing = {j for j in left if left[j] != right[j]}
        self.assertIn("waist", differing)
        self.assertIn("elbow", differing)
        self.assertGreaterEqual(len(differing), 3, f"only {differing} move")

    def test_the_shoulder_does_not_move_during_the_wave(self) -> None:
        """Holder clearance depends on the shoulder, so it is held fixed."""

        left, right = self._wave_poses()
        self.assertEqual(left["shoulder"], right["shoulder"])

    def test_the_sweep_is_big_enough_to_see(self) -> None:
        left, right = self._wave_poses()
        self.assertGreaterEqual(abs(right["waist"] - left["waist"]), 0.3)
        self.assertGreaterEqual(abs(right["elbow"] - left["elbow"]), 0.3)

    def test_the_wave_is_a_cycle_so_it_keeps_going(self) -> None:
        """Following on_arrival from the initial state must reach a loop."""

        seen: list[str] = []
        state = self.fsm["initial_state"]
        for _ in range(20):
            if state in seen:
                break
            seen.append(state)
            node = self.by_name[state]
            arrival = node.get("on_arrival")
            self.assertIsNotNone(arrival, f"{state} has no on_arrival; the wave would stop")
            state = next(t["next_state"] for t in node["transitions"] if t["name"] == arrival)
        else:
            self.fail("never settled into a cycle")
        self.assertIn(state, seen)

    def test_every_state_can_be_sent_home_by_hand(self) -> None:
        """The visualizer needs a manual way out of the wave loop."""

        for name, state in self.by_name.items():
            if name == "home":
                continue
            targets = {t["next_state"] for t in state["transitions"]}
            self.assertIn("home", targets, f"{name} cannot be sent home")


if __name__ == "__main__":
    unittest.main()
