"""Stall detection: notice when a joint is pushing hard and not moving.

This exists because of something a real arm did. Commanding the waist a few
degrees off centre made it pull 72-77 % of maximum torque with its `Moving`
flag clear and its position frozen -- a cable harness was restraining the
base. No servo reported an error: a DYNAMIXEL will happily push against an
obstruction until it overheats and shuts itself down.

Position control is P-only by default (P gain 800, I gain 0), so *some*
steady-state error under load is normal and must not be mistaken for a
stall. A stall is the combination of three things at once: a large load, a
position that is not changing, and a goal the joint has not reached.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class StallMonitor:
    """Flags a joint that has been loaded and motionless for too long.

    `load_percent` is the threshold as a percentage of maximum torque, and
    `seconds` is how long the condition must persist before it counts. The
    defaults are deliberately well above the load a joint needs to hold
    itself up against gravity.
    """

    load_percent: float = 40.0
    seconds: float = 1.0
    #: Position change below this counts as "not moving", in radians.
    still_epsilon: float = 0.004
    #: Goal error above this counts as "has not arrived", in radians.
    arrived_epsilon: float = 0.02

    _loaded_for: dict[str, float] = field(default_factory=dict)
    _previous: dict[str, float] = field(default_factory=dict)

    def reset(self, joint: str | None = None) -> None:
        if joint is None:
            self._loaded_for.clear()
            self._previous.clear()
        else:
            self._loaded_for.pop(joint, None)
            self._previous.pop(joint, None)

    def update(
        self,
        positions: dict[str, float],
        loads: dict[str, float],
        goals: dict[str, float],
        dt: float,
    ) -> list[str]:
        """Advance the monitor and return the joints now considered stalled."""

        stalled: list[str] = []
        for joint, load in loads.items():
            position = positions.get(joint)
            goal = goals.get(joint)
            if position is None or goal is None:
                continue
            previous = self._previous.get(joint)
            self._previous[joint] = position
            moving = previous is None or abs(position - previous) > self.still_epsilon
            arrived = abs(goal - position) <= self.arrived_epsilon
            if abs(load) >= self.load_percent and not moving and not arrived:
                self._loaded_for[joint] = self._loaded_for.get(joint, 0.0) + max(dt, 0.0)
                if self._loaded_for[joint] >= self.seconds:
                    stalled.append(joint)
            else:
                self._loaded_for.pop(joint, None)
        return stalled
