"""Tests for the URDF joint reader, including the real vendored RX-200 description."""

from __future__ import annotations

import os
import sys
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.urdf_limits import (  # noqa: E402
    JointInfo,
    UrdfError,
    clamp_to_limits,
    movable_joints,
    parse_joints,
)

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RX200_URDF = os.path.join(REPO, "urdf", "rx200.urdf")

# The limits as they actually stand in urdf/rx200.urdf, copied from its <limit> elements.
# Angles are radians, the finger travel is metres. waist and wrist_rotate really do stop a
# little short of +-pi: upstream writes -3.141582653589793, with an 8, not -3.14159265...
EXPECTED = {
    #  name:          (type,         lower,                upper,               velocity,          effort)
    "waist":          ("revolute",   -3.141582653589793,   3.141582653589793,   3.141592653589793, 8.0),
    "shoulder":       ("revolute",   -1.8849555921538759,  1.9722220547535925,  1.0,               18.0),
    "elbow":          ("revolute",   -1.8849555921538759,  1.6231562043547265,  3.141592653589793, 13.0),
    "wrist_angle":    ("revolute",   -1.7453292519943295,  2.1467549799530254,  3.141592653589793, 5.0),
    "wrist_rotate":   ("revolute",   -3.141582653589793,   3.141582653589793,   3.141592653589793, 1.0),
    "gripper":        ("continuous", None,                 None,                3.141592653589793, 1.0),
    "left_finger":    ("prismatic",  0.015,                0.037,               1.0,               5.0),
    "right_finger":   ("prismatic",  -0.037,               -0.015,              1.0,               5.0),
}

FIXED_JOINTS = ("ee_arm", "gripper_bar", "ee_bar", "ee_gripper")


def read_rx200() -> str:
    with open(RX200_URDF, encoding="utf-8") as handle:
        return handle.read()


SYNTHETIC = """<?xml version="1.0"?>
<robot name="synthetic">
  <link name="base"/>
  <joint name="spin" type="continuous">
    <parent link="base"/>
    <child link="wheel"/>
    <axis xyz="0 0 1"/>
    <limit effort="2" velocity="10"/>
  </joint>
  <link name="wheel"/>
  <joint name="weld" type="fixed">
    <parent link="wheel"/>
    <child link="tip"/>
  </joint>
  <link name="tip"/>
  <joint name="slide" type="prismatic">
    <parent link="tip"/>
    <child link="head"/>
    <limit lower="-0.5" upper="0.25" effort="3" velocity="1"/>
  </joint>
  <link name="head"/>
  <transmission name="t">
    <!-- a hollow joint nested in a transmission block is not a joint of the robot -->
    <joint name="not_a_joint"/>
  </transmission>
</robot>
"""


class TestRealRx200Urdf(unittest.TestCase):
    """Parse the vendored urdf/rx200.urdf, the file this driver actually ships."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.text = read_rx200()
        cls.joints = parse_joints(cls.text)

    def test_vendored_file_exists(self) -> None:
        self.assertTrue(os.path.isfile(RX200_URDF), RX200_URDF)

    def test_ros2_control_block_is_gone(self) -> None:
        """The ROS 2 block was stripped, so nobody can read its broken finger bounds.

        Checked on the parsed element tree, not the raw text: the header comment names
        ``ros2_control`` on purpose, to record why it went away.
        """

        root = ET.fromstring(self.text)
        tags = {element.tag for element in root.iter()}
        self.assertNotIn("ros2_control", tags)
        self.assertNotIn("command_interface", tags)
        self.assertNotIn("state_interface", tags)
        self.assertNotIn("hardware", tags)

    def test_all_twelve_joints_are_found(self) -> None:
        self.assertEqual(
            list(self.joints),
            [
                "waist",
                "shoulder",
                "elbow",
                "wrist_angle",
                "wrist_rotate",
                "ee_arm",
                "gripper",
                "gripper_bar",
                "ee_bar",
                "left_finger",
                "right_finger",
                "ee_gripper",
            ],
        )

    def test_expected_joint_names_present(self) -> None:
        for name in EXPECTED:
            self.assertIn(name, self.joints)

    def test_limits_match_the_file(self) -> None:
        for name, (jtype, lower, upper, velocity, effort) in EXPECTED.items():
            with self.subTest(joint=name):
                joint = self.joints[name]
                self.assertEqual(joint.joint_type, jtype)
                self.assertEqual(joint.lower, lower)
                self.assertEqual(joint.upper, upper)
                self.assertEqual(joint.velocity, velocity)
                self.assertEqual(joint.effort, effort)

    def test_parent_child_chain(self) -> None:
        """The arm is one serial chain from base_link out to gripper_link."""

        self.assertEqual(
            [(self.joints[n].parent, self.joints[n].child)
             for n in ("waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate")],
            [
                ("rx200/base_link", "rx200/shoulder_link"),
                ("rx200/shoulder_link", "rx200/upper_arm_link"),
                ("rx200/upper_arm_link", "rx200/forearm_link"),
                ("rx200/forearm_link", "rx200/wrist_link"),
                ("rx200/wrist_link", "rx200/gripper_link"),
            ],
        )

    def test_single_root_link(self) -> None:
        """Project 3 requires exactly one link that is no joint's child."""

        children = {j.child for j in self.joints.values()}
        parents = {j.parent for j in self.joints.values()}
        self.assertEqual(sorted(parents - children), ["rx200/base_link"])

    def test_continuous_joint_has_no_travel_limits(self) -> None:
        gripper = self.joints["gripper"]
        self.assertEqual(gripper.joint_type, "continuous")
        self.assertIsNone(gripper.lower)
        self.assertIsNone(gripper.upper)
        # it still declares effort and velocity
        self.assertEqual(gripper.effort, 1.0)
        self.assertEqual(gripper.velocity, 3.141592653589793)

    def test_fixed_joints_have_no_limits(self) -> None:
        for name in FIXED_JOINTS:
            with self.subTest(joint=name):
                joint = self.joints[name]
                self.assertEqual(joint.joint_type, "fixed")
                self.assertIsNone(joint.lower)
                self.assertIsNone(joint.upper)
                self.assertIsNone(joint.velocity)
                self.assertIsNone(joint.effort)

    def test_movable_joints_excludes_fixed(self) -> None:
        movable = movable_joints(self.text)
        self.assertEqual(
            list(movable),
            [
                "waist",
                "shoulder",
                "elbow",
                "wrist_angle",
                "wrist_rotate",
                "gripper",
                "left_finger",
                "right_finger",
            ],
        )
        for name in FIXED_JOINTS:
            self.assertNotIn(name, movable)
        self.assertEqual(len(movable), len(self.joints) - len(FIXED_JOINTS))

    def test_finger_limits_are_not_inverted(self) -> None:
        """The removed ROS 2 block had left_finger min 0.015 > max -0.015; the joint does not."""

        for name in ("left_finger", "right_finger"):
            with self.subTest(joint=name):
                joint = self.joints[name]
                self.assertLess(joint.lower, joint.upper)

    def test_every_joint_type_is_one_project3_supports(self) -> None:
        for joint in self.joints.values():
            with self.subTest(joint=joint.name):
                self.assertIn(
                    joint.joint_type,
                    ("revolute", "continuous", "prismatic", "fixed"),
                )


class TestSyntheticUrdf(unittest.TestCase):
    def test_nested_joint_is_ignored(self) -> None:
        """Only direct children of <robot> are joints (PR2 nests hollow ones)."""

        joints = parse_joints(SYNTHETIC)
        self.assertEqual(list(joints), ["spin", "weld", "slide"])
        self.assertNotIn("not_a_joint", joints)

    def test_continuous_without_limit_bounds(self) -> None:
        spin = parse_joints(SYNTHETIC)["spin"]
        self.assertIsNone(spin.lower)
        self.assertIsNone(spin.upper)
        self.assertEqual(spin.effort, 2.0)
        self.assertEqual(spin.velocity, 10.0)

    def test_movable_excludes_the_fixed_joint(self) -> None:
        self.assertEqual(list(movable_joints(SYNTHETIC)), ["spin", "slide"])

    def test_joint_info_is_frozen(self) -> None:
        joint = parse_joints(SYNTHETIC)["slide"]
        with self.assertRaises(Exception):
            joint.lower = 0.0  # type: ignore[misc]


class TestClampToLimits(unittest.TestCase):
    def setUp(self) -> None:
        self.joints = parse_joints(read_rx200())

    def test_inside_limits_is_unchanged(self) -> None:
        shoulder = self.joints["shoulder"]
        for position in (0.0, -1.0, 1.5, shoulder.lower, shoulder.upper):
            with self.subTest(position=position):
                self.assertEqual(clamp_to_limits(shoulder, position), position)

    def test_above_upper_clamps_down(self) -> None:
        elbow = self.joints["elbow"]
        self.assertEqual(clamp_to_limits(elbow, 3.0), elbow.upper)
        self.assertEqual(clamp_to_limits(elbow, 1e9), 1.6231562043547265)

    def test_below_lower_clamps_up(self) -> None:
        wrist = self.joints["wrist_angle"]
        self.assertEqual(clamp_to_limits(wrist, -5.0), wrist.lower)
        self.assertEqual(clamp_to_limits(wrist, -1e9), -1.7453292519943295)

    def test_prismatic_finger_clamps_in_metres(self) -> None:
        finger = self.joints["left_finger"]
        self.assertEqual(clamp_to_limits(finger, 0.0), 0.015)
        self.assertEqual(clamp_to_limits(finger, 0.02), 0.02)
        self.assertEqual(clamp_to_limits(finger, 0.5), 0.037)
        right = self.joints["right_finger"]
        self.assertEqual(clamp_to_limits(right, 0.0), -0.015)
        self.assertEqual(clamp_to_limits(right, -1.0), -0.037)

    def test_continuous_passes_through(self) -> None:
        gripper = self.joints["gripper"]
        for position in (0.0, 7.5, -7.5, 1e6):
            with self.subTest(position=position):
                self.assertEqual(clamp_to_limits(gripper, position), position)

    def test_fixed_passes_through(self) -> None:
        self.assertEqual(clamp_to_limits(self.joints["ee_arm"], 42.0), 42.0)

    def test_half_open_limits_apply_only_the_stated_bound(self) -> None:
        upper_only = JointInfo(
            name="j", joint_type="revolute", lower=None, upper=1.0,
            velocity=None, effort=None, parent="a", child="b",
        )
        self.assertEqual(clamp_to_limits(upper_only, 5.0), 1.0)
        self.assertEqual(clamp_to_limits(upper_only, -5.0), -5.0)


class TestErrors(unittest.TestCase):
    def test_malformed_xml(self) -> None:
        with self.assertRaises(UrdfError) as caught:
            parse_joints('<robot name="x"><link name="a"></robot>')
        self.assertIn("malformed URDF XML", str(caught.exception))

    def test_truncated_xml(self) -> None:
        with self.assertRaises(UrdfError):
            parse_joints('<?xml version="1.0"?><robot')

    def test_not_xml_at_all(self) -> None:
        with self.assertRaises(UrdfError):
            parse_joints("this is not xml")

    def test_empty_text(self) -> None:
        with self.assertRaises(UrdfError):
            parse_joints("   \n  ")

    def test_wrong_root_element(self) -> None:
        with self.assertRaises(UrdfError) as caught:
            parse_joints("<urdf><link name='a'/></urdf>")
        self.assertIn("expected <robot>", str(caught.exception))

    def test_joint_without_name(self) -> None:
        with self.assertRaises(UrdfError) as caught:
            parse_joints(
                "<robot><link name='a'/><link name='b'/>"
                "<joint type='fixed'><parent link='a'/><child link='b'/></joint></robot>"
            )
        self.assertIn("name", str(caught.exception))

    def test_joint_without_type(self) -> None:
        with self.assertRaises(UrdfError) as caught:
            parse_joints(
                "<robot><link name='a'/><link name='b'/>"
                "<joint name='j'><parent link='a'/><child link='b'/></joint></robot>"
            )
        self.assertIn("type", str(caught.exception))

    def test_joint_without_parent(self) -> None:
        with self.assertRaises(UrdfError) as caught:
            parse_joints(
                "<robot><link name='b'/>"
                "<joint name='j' type='fixed'><child link='b'/></joint></robot>"
            )
        self.assertIn("parent", str(caught.exception))

    def test_child_without_link_attribute(self) -> None:
        with self.assertRaises(UrdfError) as caught:
            parse_joints(
                "<robot><link name='a'/>"
                "<joint name='j' type='fixed'><parent link='a'/><child/></joint></robot>"
            )
        self.assertIn("'link' attribute", str(caught.exception))

    def test_non_numeric_limit(self) -> None:
        with self.assertRaises(UrdfError) as caught:
            parse_joints(
                "<robot><link name='a'/><link name='b'/>"
                "<joint name='j' type='revolute'><parent link='a'/><child link='b'/>"
                "<limit lower='two' upper='1'/></joint></robot>"
            )
        self.assertIn("not a number", str(caught.exception))

    def test_movable_joints_also_raises(self) -> None:
        with self.assertRaises(UrdfError):
            movable_joints("<robot")


if __name__ == "__main__":
    unittest.main()
