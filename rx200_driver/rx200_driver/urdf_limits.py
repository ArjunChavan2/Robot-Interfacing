"""Read joints and their limits out of a URDF.

Standard library only (``xml.etree.ElementTree``): this folder is handed to students on its
own, so nothing here may import a third-party package or anything else in the wider course
repository.

The scope is deliberately narrow. This module answers "what joints does this robot have,
which of them move, and how far" -- enough to range-check a command before it is written to a
servo. It does no forward kinematics and reads no geometry; ``<origin>``, ``<axis>``,
``<visual>``, ``<collision>``, ``<inertial>``, ``<mimic>`` and ``<dynamics>`` are all ignored
here (Project 3's ``robot_state_publisher`` is what reads origins and axes).

Only direct children of ``<robot>`` count as joints, matching
``project3/spec/ROBOT_DESCRIPTION.md``: real URDFs carry hollow ``<joint name="...">``
elements inside ``<gazebo>`` and ``<transmission>`` blocks, and those are not joints of the
robot.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, Optional

__all__ = [
    "UrdfError",
    "JointInfo",
    "parse_joints",
    "movable_joints",
    "clamp_to_limits",
]

#: Joint types that can be commanded to a position. Everything else is static.
MOVABLE_TYPES = ("revolute", "continuous", "prismatic")

#: Joint types whose ``<limit lower=... upper=...>`` bounds a position.
BOUNDED_TYPES = ("revolute", "prismatic")


class UrdfError(Exception):
    """The URDF text could not be read: malformed XML, or a missing required attribute."""


@dataclass(frozen=True)
class JointInfo:
    """One ``<joint>`` of the robot.

    ``lower``/``upper``/``velocity``/``effort`` are ``None`` when the URDF does not state
    them, which is the normal case for ``continuous`` and ``fixed`` joints: URDF gives a
    continuous joint no travel bounds, and a fixed joint no ``<limit>`` at all.
    """

    name: str
    joint_type: str
    lower: Optional[float]
    upper: Optional[float]
    velocity: Optional[float]
    effort: Optional[float]
    parent: str
    child: str


def _number(raw: str, where: str) -> float:
    try:
        return float(raw)
    except (TypeError, ValueError):
        raise UrdfError(f"{where}: {raw!r} is not a number") from None


def _limit_value(limit: Optional[ET.Element], attr: str, where: str) -> Optional[float]:
    if limit is None:
        return None
    raw = limit.get(attr)
    if raw is None:
        return None
    return _number(raw, f"{where}: <limit {attr}=...>")


def _required_link(joint: ET.Element, tag: str, where: str) -> str:
    child = joint.find(tag)
    if child is None:
        raise UrdfError(f"{where}: no <{tag}> element")
    link = child.get("link")
    if link is None:
        raise UrdfError(f"{where}: <{tag}> has no 'link' attribute")
    return link


def _root(urdf_text: str) -> ET.Element:
    if urdf_text is None or not urdf_text.strip():
        raise UrdfError("URDF text is empty")
    try:
        root = ET.fromstring(urdf_text)
    except ET.ParseError as exc:
        raise UrdfError(f"malformed URDF XML: {exc}") from None
    if root.tag != "robot":
        raise UrdfError(f"root element is <{root.tag}>, expected <robot>")
    return root


def parse_joints(urdf_text: str) -> Dict[str, JointInfo]:
    """Return every ``<joint>`` of the robot, keyed by name, in document order.

    Raises :class:`UrdfError` if the XML is malformed, the root element is not ``<robot>``,
    or a joint is missing its ``name``, ``type``, ``<parent link=...>`` or
    ``<child link=...>``.
    """

    joints: Dict[str, JointInfo] = {}
    for index, element in enumerate(_root(urdf_text)):
        if element.tag != "joint":
            continue

        name = element.get("name")
        if name is None:
            raise UrdfError(f"joint #{index}: no 'name' attribute")
        where = f"joint {name!r}"

        joint_type = element.get("type")
        if joint_type is None:
            raise UrdfError(f"{where}: no 'type' attribute")

        # A fixed joint has nothing to limit, and URDF lets it carry a stray <limit>
        # anyway; ignore it rather than reporting bounds for something that cannot move.
        limit = None if joint_type == "fixed" else element.find("limit")

        joints[name] = JointInfo(
            name=name,
            joint_type=joint_type,
            lower=_limit_value(limit, "lower", where),
            upper=_limit_value(limit, "upper", where),
            velocity=_limit_value(limit, "velocity", where),
            effort=_limit_value(limit, "effort", where),
            parent=_required_link(element, "parent", where),
            child=_required_link(element, "child", where),
        )
    return joints


def movable_joints(urdf_text: str) -> Dict[str, JointInfo]:
    """Return only the joints that can move, keyed by name, in document order.

    That is :func:`parse_joints` without the ``fixed`` joints.
    """

    return {
        name: info
        for name, info in parse_joints(urdf_text).items()
        if info.joint_type != "fixed"
    }


def clamp_to_limits(joint: JointInfo, position: float) -> float:
    """Clamp ``position`` into ``joint``'s travel limits.

    ``revolute`` and ``prismatic`` joints are clamped into ``[lower, upper]``; a bound the
    URDF left out is simply not applied. Every other type -- ``continuous`` above all, which
    turns without end -- is passed through unchanged.
    """

    if joint.joint_type not in BOUNDED_TYPES:
        return position
    if joint.lower is not None and position < joint.lower:
        return joint.lower
    if joint.upper is not None and position > joint.upper:
        return joint.upper
    return position
