"""Robot-level hardware operations: discover, read, hold, and command the arm.

`dxl/bus.py` speaks to servos; this speaks to *the arm*. It is the only place
that both knows the joint map and performs I/O, and it is where every safety
decision lives.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import sys
import time

from .arm import (
    JOINT_BY_NAME,
    RX200_JOINTS,
    TICKS_PER_REV,
    JointLimit,
    ServoJoint,
    radians_to_ticks,
    ticks_to_radians,
)
from .dxl import bus as dxl
from .dxl.serial_port import SerialPort

#: A firmware range this close to a whole revolution counts as full-turn, and
#: therefore as having a wrap boundary that a clamped goal could be flung
#: across. A restricted range has no such boundary near it.
FULL_TURN_SLACK = 8

ADDR_MIN_POSITION_LIMIT = 52
ADDR_MAX_POSITION_LIMIT = 48
#: Present Load, 2 bytes signed, in units of 0.1 % of maximum torque.
ADDR_PRESENT_LOAD = 126


class HardwareError(Exception):
    """The arm is not in a state the driver can safely command."""


@dataclass
class ServoState:
    """What discovery learned about one servo."""

    servo: ServoJoint
    model_name: str
    firmware: int
    operating_mode: int
    hardware_error: int
    firmware_limit: JointLimit
    present: float


@dataclass
class Arm:
    """An opened RX200.

    Construct with `Arm.open(...)`, which performs discovery. Nothing here
    writes to a servo until you call `enable_torque` or `write_goals`.
    """

    bus: dxl.Bus
    port: SerialPort
    states: dict[str, ServoState] = field(default_factory=dict)
    limits: dict[str, JointLimit] = field(default_factory=dict)
    #: Joints whose measured position is outside their own firmware range,
    #: mapped to a description. These are never commanded: see `plan_goals`.
    out_of_range: dict[str, str] = field(default_factory=dict)
    #: The largest distance, in radians, any one goal may be from the
    #: joint's measured position. Half a turn: nothing in normal use needs
    #: more, and a larger jump is the signature of a wrapped reading.
    max_single_move: float = math.pi
    _torque_enabled: bool = False
    _refused: set[str] = field(default_factory=set)

    # -- discovery ------------------------------------------------------

    @classmethod
    def open(
        cls,
        port: str | None = None,
        baud: int = 1_000_000,
        timeout: float = 0.05,
        *,
        urdf_limits: dict[str, JointLimit] | None = None,
        require_all: bool = True,
    ) -> "Arm":
        serial = SerialPort(port, baud)
        try:
            arm = cls(bus=dxl.Bus(serial, timeout=timeout), port=serial)
            arm.discover(urdf_limits=urdf_limits, require_all=require_all)
            return arm
        except Exception:
            serial.close()
            raise

    def discover(
        self,
        *,
        urdf_limits: dict[str, JointLimit] | None = None,
        require_all: bool = True,
    ) -> None:
        """Ping every mapped servo and read the state the driver depends on.

        Read-only: safe on a powered arm. The limit actually enforced per
        joint is the intersection of the URDF limit and the servo's own
        firmware limit, so a command has to be legal by both accounts.
        """

        self.states.clear()
        self.limits.clear()
        missing: list[str] = []
        for servo in RX200_JOINTS:
            try:
                ping = self.bus.ping(servo.dxl_id)
            except (dxl.Timeout, dxl.BusError):
                missing.append(f"{servo.joint} (ID {servo.dxl_id})")
                continue
            try:
                low = self.bus.read_int(servo.dxl_id, ADDR_MIN_POSITION_LIMIT, 4)
                high = self.bus.read_int(servo.dxl_id, ADDR_MAX_POSITION_LIMIT, 4)
                present_ticks = self.bus.read_int(
                    servo.dxl_id, dxl.ADDR_PRESENT_POSITION, 4, signed=True
                )
                operating_mode = self.bus.read_int(servo.dxl_id, dxl.ADDR_OPERATING_MODE, 1)
                hardware_error = self.bus.read_int(servo.dxl_id, dxl.ADDR_HARDWARE_ERROR, 1)
            except (dxl.Timeout, dxl.BusError) as exc:
                # A servo that answered PING but then stopped answering reads
                # almost always means two programs are sharing the port: the
                # bus is half duplex, so their replies collide. Say so,
                # rather than letting a Timeout traceback escape.
                raise HardwareError(
                    f"{servo.joint} (ID {servo.dxl_id}) answered PING but not a read: {exc}.\n"
                    "Is another program already talking to the arm? Only one of scan/drive/"
                    "teach/monitor/pose\ncan use the serial port at a time -- the DYNAMIXEL bus "
                    "is half duplex, so two\nreaders corrupt each other's replies. Stop the "
                    "other one and retry."
                ) from exc
            firmware_limit = JointLimit(ticks_to_radians(low), ticks_to_radians(high))
            # Only a joint that can travel a whole turn is at risk here. For
            # one of those, a position outside its range means the encoder is
            # at the wrap, and a clamped goal can be most of a revolution
            # away in the servo's frame -- which is how the waist spun into
            # the arm holder. A joint with a *restricted* range, like the
            # elbow, routinely rests a little past its soft limit when the
            # arm is folded by hand; there is no wrap near it, so clamping
            # that is an ordinary short move and must stay allowed.
            spans_full_turn = (high - low) >= TICKS_PER_REV - FULL_TURN_SLACK
            if spans_full_turn and not low <= present_ticks <= high:
                self.out_of_range[servo.joint] = (
                    f"{present_ticks} ticks, outside {low}-{high}, at the single-turn wrap"
                )
            effective = firmware_limit
            if urdf_limits and servo.joint in urdf_limits:
                effective = firmware_limit.intersect(urdf_limits[servo.joint])
            if effective.lower > effective.upper:
                raise HardwareError(
                    f"{servo.joint}: URDF limit {urdf_limits[servo.joint]} and firmware limit "
                    f"{firmware_limit} do not overlap; refusing to command it"
                )
            self.states[servo.joint] = ServoState(
                servo=servo,
                model_name=ping.model_name,
                firmware=ping.firmware,
                operating_mode=operating_mode,
                hardware_error=hardware_error,
                firmware_limit=firmware_limit,
                present=ticks_to_radians(present_ticks),
            )
            self.limits[servo.joint] = effective

        # A shadow servo must be present but is never addressed on its own.
        for servo in RX200_JOINTS:
            for shadow in servo.shadow_ids:
                try:
                    self.bus.ping(shadow)
                except (dxl.Timeout, dxl.BusError):
                    missing.append(f"{servo.joint} shadow (ID {shadow})")

        if missing and require_all:
            raise HardwareError(
                "these servos did not answer: "
                + ", ".join(missing)
                + ". Check the 12 V supply and the daisy-chain cabling, then run tools/scan.py."
            )
        faulted = [
            f"{name} (0x{state.hardware_error:02x})"
            for name, state in self.states.items()
            if state.hardware_error
        ]
        if faulted:
            raise HardwareError(
                "these servos report a hardware error: "
                + ", ".join(faulted)
                + ". Power-cycle the arm; if it persists, read Hardware Error Status per servo."
            )

    # -- the joints the driver may command ------------------------------

    @property
    def commandable(self) -> list[ServoJoint]:
        return [
            state.servo
            for state in self.states.values()
            if state.servo.commandable and self._mode_is_position(state)
        ]

    @staticmethod
    def _mode_is_position(state: ServoState) -> bool:
        return state.operating_mode in (dxl.MODE_POSITION, dxl.MODE_EXTENDED_POSITION)

    def skipped(self) -> dict[str, str]:
        """Joints discovery found but the driver will not command, and why."""

        reasons: dict[str, str] = {}
        for name, state in self.states.items():
            if not state.servo.commandable:
                reasons[name] = state.servo.note or "not commandable"
            elif not self._mode_is_position(state):
                reasons[name] = f"operating mode {state.operating_mode} is not position control"
        return reasons

    # -- reads ----------------------------------------------------------

    def read_positions(self) -> dict[str, float]:
        """Present position of every discovered joint, in radians.

        Uses one sync-read so the sample is close to simultaneous; falls back
        to individual reads for anything that did not answer in the window.
        """

        names = list(self.states)
        ids = [self.states[name].servo.dxl_id for name in names]
        raw = self.bus.sync_read(dxl.ADDR_PRESENT_POSITION, 4, ids)
        out: dict[str, float] = {}
        for name in names:
            dxl_id = self.states[name].servo.dxl_id
            data = raw.get(dxl_id)
            if data is None:
                try:
                    value = self.bus.read_int(dxl_id, dxl.ADDR_PRESENT_POSITION, 4, signed=True)
                except (dxl.Timeout, dxl.BusError):
                    continue
            else:
                value = int.from_bytes(data, "little", signed=True)
            out[name] = ticks_to_radians(value)
            self.states[name].present = out[name]
        return out

    def read_loads(self) -> dict[str, float]:
        """Present load per commandable joint, as a percentage of max torque.

        Signed: the sign is the direction the servo is pushing. A joint that
        is holding still against gravity reads a steady non-zero load, which
        is normal; a joint pulling a large load while *not* moving is jammed.
        """

        servos = self.commandable
        ids = [servo.dxl_id for servo in servos]
        raw = self.bus.sync_read(ADDR_PRESENT_LOAD, 2, ids)
        out: dict[str, float] = {}
        for servo in servos:
            data = raw.get(servo.dxl_id)
            if data is None:
                continue
            out[servo.joint] = int.from_bytes(data, "little", signed=True) / 10.0
        return out

    # -- writes ---------------------------------------------------------

    def set_profile(self, velocity: int, acceleration: int) -> None:
        """Set each commandable servo's trapezoidal profile.

        This is the servo's own smoothing, underneath the driver's slew
        limiter: even a single large goal step is then executed as a ramped
        move rather than at full torque.
        """

        for servo in self.commandable:
            self.bus.write_int(servo.dxl_id, dxl.ADDR_PROFILE_ACCELERATION, acceleration, 4)
            self.bus.write_int(servo.dxl_id, dxl.ADDR_PROFILE_VELOCITY, velocity, 4)

    def enable_torque(self, enable: bool = True) -> None:
        """Turn holding torque on or off for every commandable servo.

        Disabling torque makes the arm go limp, so it will fall under its own
        weight from anything but a resting pose. The driver never does this
        on exit for that reason.
        """

        for servo in self.commandable:
            self.bus.write_int(servo.dxl_id, dxl.ADDR_TORQUE_ENABLE, 1 if enable else 0, 1)
        self._torque_enabled = enable

    @property
    def torque_enabled(self) -> bool:
        return self._torque_enabled

    def read_torque(self) -> dict[str, bool]:
        return {
            name: bool(self.bus.read_int(state.servo.dxl_id, dxl.ADDR_TORQUE_ENABLE, 1))
            for name, state in self.states.items()
        }

    def plan_goals(self, goals: dict[str, float]) -> dict[str, float]:
        """What `write_goals` would command: clamped, and commandable only.

        Separate from the write so `--dry-run` reports exactly what the real
        run would do, rather than the caller's unfiltered request.

        Two joints are refused rather than clamped, because for them a
        clamped goal is more dangerous than no goal at all:

        * one whose measured position is outside its own firmware range. A
          full-range joint spans exactly one turn (0 to 4095 ticks), so a
          position past the end sits at the wrap boundary, and the clamped
          goal can be most of a revolution away in the servo's own frame.
          This is not hypothetical: a waist resting at 4185 ticks was
          clamped to 4094 and spun nearly a full turn into the arm holder.
        * one whose goal is further than `max_single_move` from where it
          actually is. Nothing in normal operation needs half a turn in one
          command, so such a goal is far better treated as a mistake.
        """

        planned: dict[str, float] = {}
        for servo in self.commandable:
            joint = servo.joint
            if joint not in goals:
                continue
            requested = goals[joint]
            if not math.isfinite(requested):
                continue
            if joint in self.out_of_range:
                self._refuse(joint, f"it is resting outside its firmware range ({self.out_of_range[joint]})")
                continue
            safe = self.limits[joint].clamp(requested)
            measured = self.states[joint].present
            if abs(safe - measured) > self.max_single_move:
                self._refuse(
                    joint,
                    f"the goal {safe:+.4f} rad is {abs(safe - measured):.3f} rad from its "
                    f"measured {measured:+.4f} rad, beyond the {self.max_single_move:.3f} rad "
                    "single-move limit",
                )
                continue
            planned[joint] = safe
        return planned

    def _refuse(self, joint: str, why: str) -> None:
        """Report a refused joint once, not once per control cycle."""

        if joint in self._refused:
            return
        self._refused.add(joint)
        print(
            f"  REFUSING to command {joint}: {why}.\n"
            f"  Move it by hand to somewhere inside its range and restart. Commanding it\n"
            f"  could rotate it the long way round.",
            file=sys.stderr,
        )

    def write_goals(self, goals: dict[str, float]) -> dict[str, float]:
        """Clamp `goals` to the effective limits and sync-write them.

        Returns what was actually commanded. One broadcast sync-write draws no
        status packets, which is what keeps a 10-20 Hz loop comfortable even
        with the FTDI latency timer at its 16 ms default.
        """

        commanded = self.plan_goals(goals)
        if commanded:
            payload = {
                self.states[joint].servo.dxl_id: radians_to_ticks(value).to_bytes(4, "little")
                for joint, value in commanded.items()
            }
            self.bus.sync_write(dxl.ADDR_GOAL_POSITION, 4, payload)
        return commanded

    # -- lifecycle ------------------------------------------------------

    def close(self) -> None:
        self.port.close()

    def __enter__(self) -> "Arm":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()


def wait_until_still(arm: Arm, tolerance: float = 0.01, timeout: float = 5.0) -> bool:
    """Block until successive position reads agree, or `timeout` elapses."""

    previous = arm.read_positions()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        time.sleep(0.1)
        current = arm.read_positions()
        if all(abs(current.get(j, p) - p) <= tolerance for j, p in previous.items()):
            return True
        previous = current
    return False
