"""The RX200's joint-to-servo map, unit conversion, and limit arithmetic.

This is the layer that knows a *robot* rather than a *bus*: which servo moves
which URDF joint, how radians become encoder ticks, and what counts as a safe
command. It performs no I/O.

Why the map is written down here rather than read from an Interbotix YAML:
this folder deliberately has no ROS 2 and no Interbotix packages to read a
motor config from. The values below were confirmed against the actual arm by
`tools/scan.py` and by reading each servo's control table:

  * ID 3 reports Secondary(Shadow) ID = 2, so it mirrors the shoulder. A
    servo with a secondary ID also answers packets addressed to that ID, so
    commanding ID 2 moves both shoulder motors. ID 3 MUST NOT be commanded
    separately -- doing so fights the pair against each other.
  * Each servo's firmware Min/Max Position Limit matches the corresponding
    URDF <limit> to within a tick, which is what ties this map to
    `urdf/rx200.urdf`.
  * Reverse-rotation is set in each servo's own Drive Mode register (IDs 3,
    4 and 5 on this arm), so the firmware applies the sign and the tick
    conversion here stays uniform in both directions.

Run `tools/scan.py` against your own arm before trusting this map; the lab's
arms have been re-motored (XL430/XL330 rather than the catalogue's XM430) and
yours may differ again.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

# X-series encoders: 4096 counts per revolution, with 2048 at the joint's
# zero. True for XL430-W250 and XL330-M077 alike, which is every servo on
# this arm.
TICKS_PER_REV = 4096
CENTER_TICK = 2048
RADIANS_PER_TICK = 2.0 * math.pi / TICKS_PER_REV


@dataclass(frozen=True)
class ServoJoint:
    """One URDF joint and the servo that moves it."""

    joint: str
    dxl_id: int
    shadow_ids: tuple[int, ...] = ()
    commandable: bool = True
    note: str = ""


# Ordered base-to-tip, which is also the order the status table prints in.
RX200_JOINTS: tuple[ServoJoint, ...] = (
    ServoJoint("waist", 1),
    ServoJoint("shoulder", 2, shadow_ids=(3,), note="ID 3 shadows ID 2; never command it directly"),
    ServoJoint("elbow", 4),
    ServoJoint("wrist_angle", 5),
    ServoJoint("wrist_rotate", 6),
    # The Interbotix stack runs the gripper in PWM (force) mode, and that is
    # how this arm is configured. A position goal is meaningless in PWM mode,
    # and forcing it into position mode risks crushing whatever it holds, so
    # the driver leaves the gripper alone unless explicitly asked.
    ServoJoint("gripper", 7, commandable=False, note="PWM/force mode; not position-controlled"),
)

JOINT_BY_NAME = {servo.joint: servo for servo in RX200_JOINTS}

#: URDF joints that exist but are not independently actuated. The fingers are
#: driven by the gripper servo through the mimic/linkage, not by a servo of
#: their own, so a /joint_states entry for them commands nothing.
PASSIVE_JOINTS = frozenset({"left_finger", "right_finger"})


def ticks_to_radians(ticks: int) -> float:
    return (ticks - CENTER_TICK) * RADIANS_PER_TICK


def radians_to_ticks(radians: float) -> int:
    return int(round(radians / RADIANS_PER_TICK)) + CENTER_TICK


def clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


@dataclass
class JointLimit:
    """The safe travel of one joint, in radians.

    `lower`/`upper` are the intersection of the URDF limit and the servo's
    own firmware limit: a command is rejected unless both agree it is legal.
    """

    lower: float
    upper: float

    def clamp(self, radians: float) -> float:
        return clamp(radians, self.lower, self.upper)

    def contains(self, radians: float) -> bool:
        return self.lower <= radians <= self.upper

    def intersect(self, other: "JointLimit") -> "JointLimit":
        return JointLimit(max(self.lower, other.lower), min(self.upper, other.upper))

    def __str__(self) -> str:
        return f"[{self.lower:+.4f}, {self.upper:+.4f}] rad"


class SlewLimiter:
    """Rate-limits each joint's commanded position.

    The arm must not be asked to jump. A student's `/joint_states` can change
    discontinuously -- a new robot loads, a reset fires, the simulation is
    dragged by a slider, or the first message arrives while the real arm is
    still folded in its sleep pose. Commanding that difference in one cycle
    is how a real arm slams into its stop or into the table. Instead the
    driver walks the goal towards the target at `max_rate` radians per
    second, so a large jump becomes a controlled move and the arm is always
    following something physically reachable.
    """

    def __init__(self, max_rate: float) -> None:
        if max_rate <= 0:
            raise ValueError("max_rate must be positive")
        self.max_rate = max_rate
        self._goal: dict[str, float] = {}

    def seed(self, positions: dict[str, float]) -> None:
        """Start from where the arm actually is, so the first step is small."""

        self._goal.update(positions)

    def goal(self, joint: str) -> float | None:
        return self._goal.get(joint)

    def step(self, targets: dict[str, float], dt: float) -> dict[str, float]:
        """Advance each joint's goal towards its target and return the goals."""

        budget = self.max_rate * max(dt, 0.0)
        for joint, target in targets.items():
            current = self._goal.get(joint)
            if current is None:
                self._goal[joint] = target
                continue
            delta = target - current
            if abs(delta) <= budget:
                self._goal[joint] = target
            else:
                self._goal[joint] = current + math.copysign(budget, delta)
        return dict(self._goal)

    def at_target(self, targets: dict[str, float], tolerance: float = 1e-4) -> bool:
        return all(abs(self._goal.get(j, t) - t) <= tolerance for j, t in targets.items())
