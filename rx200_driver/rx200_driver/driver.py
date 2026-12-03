"""The bridge: a Project 3 runtime's `/joint_states` becomes real arm motion.

    your P3 runtime (make demo)            this driver                 the arm
    ---------------------------            -----------                 -------
    joint_state_publisher  --/joint_states--> subscribe
    robot_state_publisher                     clamp + slew-limit
    robot_world_state_publisher               sync-write goals  --USB--> servos

There is no ROS 1, no ROS 2, no DDS and no WebSocket anywhere in this path.
The driver is an ordinary external client of the same raw TCP, newline-
delimited JSON rosbridge interface on 127.0.0.1:9095 that the course grader
and visualizer use, so it works against any conforming Project 3 submission
in any of the four languages.

Direction of flow: the runtime commands, the arm follows. The driver never
publishes `/joint_states`, because in a `make demo` runtime the student's own
`joint_state_publisher` owns that topic and two publishers would fight. Use
`tools/monitor.py` to watch the real arm's measured positions instead.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import signal
import sys
import time
from typing import Any, Iterable

from .arm import JointLimit, PASSIVE_JOINTS, SlewLimiter
from . import holder
from .hardware import Arm, HardwareError
from .host import detect_host, wsl_notes
from .rosbridge import Rosbridge, RosbridgeError, RosbridgeTimeout
from .stall import StallMonitor
from .urdf_limits import UrdfError, movable_joints

JOINT_STATES = "/joint_states"
JOINT_TRAJECTORY = "/joint_trajectory"
SET_PARAM = "/param_server/set_param"
GET_PARAM = "/param_server/get_param"
DESCRIPTION_STATUS = "/robot_state_publisher/description_status"
ROBOT_DESCRIPTION = "robot_description"

# spec/FK_API.md: robot_state_publisher must set a description status for the
# new version within 2 seconds of set_param replying.
PICKUP_TIMEOUT = 5.0


class DriverError(Exception):
    """The driver cannot start, or cannot keep running safely."""


def urdf_limits(urdf_text: str) -> dict[str, JointLimit]:
    """The movable joints' URDF limits, as the arm layer's limit type.

    A continuous joint has no limit in a URDF, so it is left out and only the
    servo's firmware limit constrains it.
    """

    out: dict[str, JointLimit] = {}
    for name, info in movable_joints(urdf_text).items():
        if info.lower is not None and info.upper is not None:
            out[name] = JointLimit(info.lower, info.upper)
    return out


def joint_trajectory_targets(
    message: Any, known: Iterable[str]
) -> tuple[dict[str, float], list[str]]:
    """Pull `{joint: radians}` out of a `trajectory_msgs/JointTrajectory`.

    The last point is the setpoint, as the course reference's
    `joint_state_publisher` does. Joints the message does not name keep
    whatever setpoint they already had, so a partial trajectory moves only
    what it mentions.
    """

    if not isinstance(message, dict):
        raise DriverError(f"{JOINT_TRAJECTORY} message is not an object: {type(message).__name__}")
    names = message.get("joint_names")
    points = message.get("points")
    if not isinstance(names, list) or not isinstance(points, list) or not points:
        raise DriverError(f"{JOINT_TRAJECTORY} message lacks `joint_names` or a non-empty `points`")
    last = points[-1]
    if not isinstance(last, dict) or not isinstance(last.get("positions"), list):
        raise DriverError(f"{JOINT_TRAJECTORY} last point has no `positions` list")
    return _pair(names, last["positions"], known)


def joint_state_targets(
    message: Any, known: Iterable[str]
) -> tuple[dict[str, float], list[str]]:
    """Pull `{joint: radians}` out of a `sensor_msgs/JointState` message.

    Returns the targets for joints this arm actually has, plus the names that
    were ignored. Names the arm does not have are not an error: a student's
    runtime publishes every movable joint of whatever robot is loaded, which
    includes the gripper fingers here, and may be an entirely different robot.
    """

    if not isinstance(message, dict):
        raise DriverError(f"{JOINT_STATES} message is not an object: {type(message).__name__}")
    names = message.get("name")
    positions = message.get("position")
    if not isinstance(names, list) or not isinstance(positions, list):
        raise DriverError(f"{JOINT_STATES} message lacks list `name`/`position` fields")
    return _pair(names, positions, known)


def _pair(
    names: list[Any], positions: list[Any], known: Iterable[str]
) -> tuple[dict[str, float], list[str]]:
    """Zip names with positions, keeping the usable pairs for known joints."""

    known_set = set(known)
    targets: dict[str, float] = {}
    ignored: list[str] = []
    for index, name in enumerate(names):
        if not isinstance(name, str) or index >= len(positions):
            continue
        value = positions[index]
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
            continue
        if name in known_set:
            targets[name] = float(value)
        else:
            ignored.append(name)
    return targets, ignored


def load_description(bridge: Rosbridge, urdf_text: str) -> int:
    """Push the RX200 URDF into the runtime's parameter server.

    The runtime starts with no `robot_description`, so without this the
    student's pipeline has no robot and publishes no `/tf`. Loading it from
    here means the physical arm and the runtime's kinematics are guaranteed
    to be the same robot.
    """

    reply = bridge.call_service(SET_PARAM, {"name": ROBOT_DESCRIPTION, "value": urdf_text})
    if reply.get("result") is not True:
        raise DriverError(f"{SET_PARAM} refused the URDF: {reply.get('status') or reply}")
    version = (reply.get("values") or {}).get("version")
    if not isinstance(version, int):
        raise DriverError(f"{SET_PARAM} returned no version: {reply}")
    _await_acceptance(bridge, version)
    return version


def _await_acceptance(bridge: Rosbridge, version: int) -> None:
    """Confirm robot_state_publisher actually accepted that version."""

    deadline = time.monotonic() + PICKUP_TIMEOUT
    last: object = "no status yet"
    while time.monotonic() < deadline:
        try:
            reply = bridge.call_service(GET_PARAM, {"name": DESCRIPTION_STATUS}, timeout=1.0)
        except RosbridgeTimeout:
            continue
        status = (reply.get("values") or {}).get("value")
        if isinstance(status, dict) and isinstance(status.get("version"), int):
            if status["version"] >= version:
                if status.get("accepted") is True:
                    return
                raise DriverError(
                    "the runtime rejected urdf/rx200.urdf: "
                    f"{status.get('error') or '(no reason given)'}"
                )
            last = status
        else:
            last = status
        time.sleep(0.1)
    raise DriverError(
        f"robot_state_publisher did not report a description status for version {version} "
        f"within {PICKUP_TIMEOUT:.0f}s (last: {str(last)[:200]}). Is your robot_state_publisher "
        "running and polling robot_description?"
    )


@dataclass
class DriverConfig:
    host: str = "127.0.0.1"
    port: int = 9095
    rate: float = 20.0
    max_rate: float = 0.5          # radians per second, per joint
    profile_velocity: int = 60     # servo units; 0 would mean "as fast as possible"
    profile_acceleration: int = 20
    stale_after: float = 2.0       # seconds without a /joint_states message
    #: Where targets come from. "joint_states" follows whatever publishes
    #: that topic (needs a joint_state_publisher). "trajectory" takes
    #: setpoints from /joint_trajectory and publishes the *measured* arm as
    #: /joint_states, closing the loop on real hardware -- see
    #: `Driver.run`'s docstring for why that matters for a choreography.
    source: str = "joint_states"
    stall_load: float = 40.0       # percent of max torque; 0 disables the check
    stall_seconds: float = 1.0
    load_urdf: bool = True
    lift_clear: bool = True        # lift out of the holder before anything else
    lift_timeout: float = 15.0
    enable_torque: bool = False
    dry_run: bool = False
    verbose: bool = False
    require_all: bool = True       # every mapped servo must answer at startup


class Driver:
    """Owns the rosbridge connection, the arm, and the control loop."""

    def __init__(self, arm: Arm, bridge: Rosbridge, config: DriverConfig) -> None:
        self.arm = arm
        self.bridge = bridge
        self.config = config
        self._stop = False
        self._targets: dict[str, float] = {}
        self.limiter = SlewLimiter(config.max_rate)
        self.stalls = StallMonitor(config.stall_load, config.stall_seconds)
        #: Joints parked at their measured position after stalling.
        self._parked: dict[str, float] = {}
        self._stall_checked_at = 0.0
        #: Set while the arm has not been confirmed clear of the holder. The
        #: blocked joint is then held where it is rather than driven into the
        #: cradle. Starts locked: the arm is assumed seated until proven out.
        self._blocked_locked = True
        self._blocked_at: float | None = None

    # -- setup ----------------------------------------------------------

    def prepare_arm(self) -> None:
        """Seed the limiter from the arm's real pose and arm the servos.

        Seeding matters: the limiter's first step is then measured from where
        the arm physically is, not from zero, so a folded arm eases out of its
        sleep pose instead of being told to jump to it.
        """

        present = self.arm.read_positions()
        self.limiter.seed(present)
        if self.config.dry_run:
            # Nothing is written, so nothing can hit the holder; report what
            # a real run would do instead.
            if holder.needs_lift(present):
                print(
                    f"  would lift clear of the holder first: {holder.LIFT_JOINT} "
                    f"{present.get(holder.LIFT_JOINT, float('nan')):+.4f} -> "
                    f"{holder.CLEAR_SHOULDER:+.4f} rad"
                )
            self._blocked_locked = False  # a dry run drives nothing
            return
        self.arm.set_profile(self.config.profile_velocity, self.config.profile_acceleration)
        if self.config.enable_torque:
            # Command the present pose before energising, so enabling torque
            # cannot snap the arm to a stale goal left in the servos.
            self.arm.write_goals(present)
            self.arm.enable_torque(True)
            self.lift_clear(present)
        else:
            if holder.needs_lift(present):
                print(
                    f"  the arm is folded in the holder and torque is off, so it cannot be\n"
                    f"  lifted clear. {holder.BLOCKED_JOINT} will be held where it is; the\n"
                    f"  holder would jam it. Pass --enable-torque to lift and rotate.",
                    file=sys.stderr,
                )
            else:
                self._blocked_locked = False

    def lift_clear(self, present: dict[str, float]) -> None:
        """Raise the shoulder out of the cradle before anything else moves.

        The holder blocks base rotation while the arm is folded into it, and
        a blocked servo pushes until it overheats rather than reporting an
        error. So the lift happens first, by itself, and the blocked joint
        stays locked until the arm is confirmed clear.
        """

        if not self.config.lift_clear:
            if holder.needs_lift(present):
                print(
                    f"  --no-lift-clear given and the arm is folded in the holder; "
                    f"{holder.BLOCKED_JOINT} stays locked.",
                    file=sys.stderr,
                )
            else:
                self._blocked_locked = False
            return

        if not holder.needs_lift(present):
            print(f"  already clear of the holder ({holder.LIFT_JOINT} "
                  f"{present.get(holder.LIFT_JOINT, float('nan')):+.4f} rad)")
            self._blocked_locked = False
            return

        start = present.get(holder.LIFT_JOINT, float("nan"))
        print(f"lifting clear of the holder: {holder.LIFT_JOINT} {start:+.4f} -> "
              f"{holder.CLEAR_SHOULDER:+.4f} rad")
        targets = self.arm.plan_goals(holder.lift_targets(present))
        lifter = SlewLimiter(self.config.max_rate)
        lifter.seed(present)
        deadline = time.monotonic() + self.config.lift_timeout
        previous = time.monotonic()
        period = 1.0 / self.config.rate

        while time.monotonic() < deadline:
            now = time.monotonic()
            dt, previous = now - previous, now
            self.arm.write_goals(lifter.step(targets, dt))
            time.sleep(max(0.0, period - (time.monotonic() - now)))
            measured = self.arm.read_positions()
            if holder.lift_done(measured):
                print(f"  clear: {holder.LIFT_JOINT} now "
                      f"{measured.get(holder.LIFT_JOINT, float('nan')):+.4f} rad")
                self._blocked_locked = False
                self.limiter.seed(measured)
                return
            loads = self.arm.read_loads()
            load = abs(loads.get(holder.LIFT_JOINT, 0.0))
            if self.config.stall_load > 0 and load >= self.config.stall_load:
                lifted = measured.get(holder.LIFT_JOINT, float("nan"))
                self.arm.write_goals(measured)
                raise DriverError(
                    f"the lift stalled: {holder.LIFT_JOINT} is pulling {load:.1f}% of maximum "
                    f"torque at {lifted:+.4f} rad, short of {holder.CLEAR_SHOULDER:+.4f}.\n"
                    "Something is obstructing the arm. Clear it, or lift the arm out of the "
                    "holder by hand and restart."
                )

        measured = self.arm.read_positions()
        self.arm.write_goals(measured)
        raise DriverError(
            f"the arm did not come clear of the holder within {self.config.lift_timeout:.0f}s "
            f"({holder.LIFT_JOINT} reached "
            f"{measured.get(holder.LIFT_JOINT, float('nan')):+.4f}, wanted "
            f"{holder.CLEAR_SHOULDER - holder.LIFT_TOLERANCE:+.4f}). Raise --lift-timeout or "
            "--max-rate, or lift the arm out by hand."
        )

    # -- the loop -------------------------------------------------------

    def request_stop(self, *_: object) -> None:
        self._stop = True

    def run(self) -> int:
        """Follow setpoints onto the arm until interrupted.

        In `trajectory` mode the driver closes the loop on hardware: it takes
        setpoints from `/joint_trajectory` and publishes the arm's *measured*
        positions as `/joint_states`.

        That is not a stylistic choice. In `joint_states` mode a
        choreography runs at the *simulation's* pace: the reference
        `joint_state_publisher` servos at gain 50/s, so it arrives almost
        instantly, the FSM takes its `on_arrival` transition within a cycle
        or two, and a rate-limited real arm reverses direction long before it
        has gone anywhere. A wave with +-0.3 rad of travel came out as a
        0.06 rad twitch. Raising the slew rate does not fix it, because the
        simulation always arrives first.

        With the real arm publishing `/joint_states`, the FSM's arrival test
        is measured on hardware, so each state holds until the arm actually
        gets there and the choreography plays at the arm's own pace. It also
        needs no `joint_state_publisher`, so it works against a bare
        `make run`.
        """

        trajectory = self.config.source == "trajectory"
        topic = JOINT_TRAJECTORY if trajectory else JOINT_STATES
        parse = joint_trajectory_targets if trajectory else joint_state_targets
        self.bridge.subscribe(
            topic,
            "trajectory_msgs/JointTrajectory" if trajectory else "sensor_msgs/JointState",
        )
        if trajectory:
            self.bridge.advertise(JOINT_STATES, "sensor_msgs/JointState")
        # `known` is every joint of this robot, so the "ignoring joints this
        # arm does not have" report stays quiet about the gripper and fingers.
        # Only the commandable subset is actually driven.
        known = set(self.arm.limits) | PASSIVE_JOINTS
        drivable = {servo.joint for servo in self.arm.commandable}
        period = 1.0 / self.config.rate
        last_count = -1
        last_message_at = time.monotonic()
        warned_stale = False
        previous = time.monotonic()

        print(f"following {topic} at {self.config.rate:g} Hz; Ctrl-C to stop")
        if trajectory:
            print(f"  closed loop: publishing the measured arm on {JOINT_STATES}")
        while not self._stop:
            now = time.monotonic()
            dt = now - previous
            previous = now

            if not self.bridge.connected:
                print("\nrosbridge connection closed by the runtime; stopping", file=sys.stderr)
                return 1

            count = self.bridge.message_count(topic)
            message = self.bridge.latest(topic)
            if message is not None and count != last_count:
                last_count = count
                last_message_at = now
                warned_stale = False
                targets, ignored = parse(message, known)
                if self.config.verbose and ignored:
                    print(f"  ignoring joints this arm does not have: {sorted(set(ignored))}")
                self._targets = {j: v for j, v in targets.items() if j in drivable}

            if message is None:
                if now - last_message_at > self.config.stale_after and not warned_stale:
                    print(self._nothing_publishing(trajectory), file=sys.stderr)
                    warned_stale = True
                # Keep reporting the arm even with no setpoint yet: the FSM
                # cannot decide it has arrived, nor publish its first
                # setpoint, if nothing tells it where the arm is.
                if trajectory and not self.config.dry_run:
                    self._publish_measured()
                time.sleep(period)
                continue

            # A stale setpoint is only a problem when something is supposed
            # to be streaming. The FSM publishes `/joint_trajectory` once on
            # entering a state and then waits, so in trajectory mode an old
            # message is normal and we keep driving towards it.
            if not trajectory and now - last_message_at > self.config.stale_after:
                if not warned_stale:
                    print(
                        f"  no {JOINT_STATES} for {now - last_message_at:.1f}s; holding position",
                        file=sys.stderr,
                    )
                    warned_stale = True
                time.sleep(period)
                continue

            goals = self.limiter.step(self._targets, dt)
            goals.update(self._parked)
            goals = self._hold_blocked_joint(goals, now)
            if self.config.dry_run:
                if self.config.verbose:
                    print("  would command " + self._format(self.arm.plan_goals(goals)))
            else:
                commanded = self.arm.write_goals(goals)
                self._check_stalls(commanded, now)
                if trajectory:
                    self._publish_measured()
                if self.config.verbose:
                    print("  " + self._format(commanded))

            time.sleep(max(0.0, period - (time.monotonic() - now)))

        print("\nstopped. Holding torque is left as it was: a torque-off arm falls.")
        return 0

    def _nothing_publishing(self, trajectory: bool) -> str:
        if trajectory:
            return (
                f"  nothing is publishing {JOINT_TRAJECTORY}. Start your finite_state_machine\n"
                "  and give it a choreography, or deploy one with /fsm/update_logic. The arm's\n"
                f"  measured pose is still going out on {JOINT_STATES}."
            )
        return (
            f"  nothing is publishing {JOINT_STATES}. A graded `make run` never\n"
            "  does, by design. Either start your submission with `make demo` so your\n"
            "  joint_state_publisher provides it, or use one of the modes that does not\n"
            "  need it:\n"
            "      python3 tools/drive.py --source trajectory   (FSM drives the real arm)\n"
            "      python3 tools/teach.py                       (hand-guide the arm)"
        )

    def _publish_measured(self) -> None:
        """Report the arm's real pose on `/joint_states`.

        Clamped into the joints' limits for the same reason teach mode
        clamps: the contract promises a runtime only in-limit positions, and
        a real arm can rest outside them.
        """

        measured = self.arm.read_positions()
        if not measured:
            return
        safe = {
            joint: (self.arm.limits[joint].clamp(value) if joint in self.arm.limits else value)
            for joint, value in measured.items()
        }
        self.bridge.publish(JOINT_STATES, joint_state_message(safe, time.time()))

    def _hold_blocked_joint(self, goals: dict[str, float], now: float) -> dict[str, float]:
        """Drop the holder-blocked joint from the goals while still seated.

        The lift normally clears this at startup. This is the backstop for
        the cases where it could not run -- torque off, `--no-lift-clear` --
        so the driver can never drive the waist into the cradle and leave a
        servo pushing against it.
        """

        if not self._blocked_locked or holder.BLOCKED_JOINT not in goals:
            return goals
        held = {joint: value for joint, value in goals.items() if joint != holder.BLOCKED_JOINT}
        if self._blocked_at is None or now - self._blocked_at > 10.0:
            self._blocked_at = now
            print(
                f"  holding {holder.BLOCKED_JOINT}: the arm is not confirmed clear of the "
                f"holder, which would jam it. Other joints follow normally.",
                file=sys.stderr,
            )
        return held

    #: How often to poll load, in seconds. Each poll is a sync-read round
    #: trip, which the FTDI latency timer makes expensive, so it runs well
    #: below the control-loop rate.
    STALL_POLL_PERIOD = 0.25

    def _check_stalls(self, commanded: dict[str, float], now: float) -> None:
        """Park any joint that is pushing hard without moving.

        A DYNAMIXEL will push against an obstruction until it overheats and
        shuts down, reporting no error until it does. Parking the joint at
        its measured position stops the pushing while leaving the rest of
        the arm following normally.
        """

        if self.config.stall_load <= 0 or not self.config.enable_torque or not commanded:
            return
        if now - self._stall_checked_at < self.STALL_POLL_PERIOD:
            return
        dt = now - self._stall_checked_at if self._stall_checked_at else self.STALL_POLL_PERIOD
        self._stall_checked_at = now

        positions = self.arm.read_positions()
        loads = self.arm.read_loads()
        for joint in self.stalls.update(positions, loads, commanded, dt):
            if joint in self._parked:
                continue
            here = positions.get(joint, commanded[joint])
            self._parked[joint] = here
            self.limiter.seed({joint: here})
            print(
                f"\n  STALL: {joint} is pulling {loads.get(joint, 0.0):+.1f}% of maximum torque\n"
                f"  without moving, {abs(commanded[joint] - here):.3f} rad short of its goal.\n"
                f"  Parking it at {here:+.4f} rad so it stops pushing. Check for an\n"
                f"  obstruction, a taut cable, or a joint already against its stop.\n"
                f"  The other joints keep following.",
                file=sys.stderr,
            )

    def _format(self, goals: dict[str, float]) -> str:
        return " ".join(f"{j}={v:+.3f}" for j, v in sorted(goals.items()))


def joint_state_message(positions: dict[str, float], stamp: float) -> dict[str, Any]:
    """Build a `sensor_msgs/JointState` the course contract accepts.

    `header.stamp` must carry integer `sec`/`nanosec`, and the runtime copies
    this stamp onto every `/tf` entry it derives from the message.
    """

    seconds = int(stamp)
    names = sorted(positions)
    return {
        "header": {
            "stamp": {"sec": seconds, "nanosec": int((stamp - seconds) * 1e9)},
            "frame_id": "",
        },
        "name": names,
        "position": [positions[name] for name in names],
        "velocity": [],
        "effort": [],
    }


class TeachDriver:
    """Publish the *physical* arm's measured pose as `/joint_states`.

    This is the mode that works against a bare `make run`, which is the only
    runtime a submission is actually required to provide: `make demo` and
    `joint_state_publisher` are recommended but ungraded, and the starter
    ships `make demo` as a failing stub, so nothing guarantees anything in
    the runtime publishes `/joint_states`. The contract instead says those
    messages "come only from external clients" during grading -- so being
    that external client is the sanctioned design, and it is what the course
    visualizer's direct mode does too.

    Data flows the opposite way from `Driver`: the arm leads and the
    runtime's kinematics follow. Torque must be off so the arm can be
    hand-guided, so this mode never commands a servo and never energises
    one. It is strictly read-only on the hardware.

    Do not run this at the same time as a student's own
    `joint_state_publisher`: two publishers of `/joint_states` overwrite each
    other at about 10 Hz, and since each message *replaces* the joint state,
    whichever wrote last wins.
    """

    def __init__(self, arm: Arm, bridge: Rosbridge, config: DriverConfig) -> None:
        self.arm = arm
        self.bridge = bridge
        self.config = config
        self._stop = False
        self._warned_clamped: set[str] = set()

    def request_stop(self, *_: object) -> None:
        self._stop = True

    def publishable(self, measured: dict[str, float]) -> dict[str, float]:
        """Clamp measured positions into the joints' limits before publishing.

        A real arm can rest *outside* a joint's limit: soft position limits
        constrain goals, not where gravity and a human hand leave the arm.
        This lab arm's elbow sits about 0.10 rad beyond its upper limit when
        folded in its sleep pose.

        That matters because the contract says a runtime "will only receive
        revolute and prismatic positions within their limits", and forward
        kinematics MUST NOT clamp. Publishing an out-of-limit position would
        hand the runtime an input it is entitled not to handle, so the
        clamping belongs here, in the publisher, and is reported once per
        joint rather than silently.
        """

        out: dict[str, float] = {}
        for joint, value in measured.items():
            limit = self.arm.limits.get(joint)
            if limit is None:
                out[joint] = value
                continue
            clamped = limit.clamp(value)
            if abs(clamped - value) > 1e-6 and joint not in self._warned_clamped:
                self._warned_clamped.add(joint)
                print(
                    f"  note: {joint} rests at {value:+.4f} rad, outside its limit "
                    f"{limit}.\n  Publishing the clamped value {clamped:+.4f}, because the "
                    "course contract\n  promises your runtime only in-limit positions.",
                    file=sys.stderr,
                )
            out[joint] = clamped
        return out

    def run(self) -> int:
        self.bridge.advertise(JOINT_STATES, "sensor_msgs/JointState")
        period = 1.0 / self.config.rate
        energised = [name for name, on in self.arm.read_torque().items() if on]
        if energised:
            print(
                "  warning: torque is ON for "
                + ", ".join(sorted(energised))
                + ". You cannot hand-guide an energised joint. Relax the arm onto a rest\n"
                "  first, then disable torque, or it will drop when you do.",
                file=sys.stderr,
            )
        print(f"publishing measured positions on {JOINT_STATES} at {self.config.rate:g} Hz; Ctrl-C to stop")

        while not self._stop:
            started = time.monotonic()
            if not self.bridge.connected:
                print("\nrosbridge connection closed by the runtime; stopping", file=sys.stderr)
                return 1
            positions = self.publishable(self.arm.read_positions())
            if positions:
                self.bridge.publish(JOINT_STATES, joint_state_message(positions, time.time()))
                if self.config.verbose:
                    print("  " + " ".join(f"{j}={v:+.3f}" for j, v in sorted(positions.items())))
            else:
                print("  no servo answered this cycle", file=sys.stderr)
            time.sleep(max(0.0, period - (time.monotonic() - started)))

        print("\nstopped. No servo was written; torque is exactly as you left it.")
        return 0


def connect(config: DriverConfig) -> Rosbridge:
    try:
        return Rosbridge(config.host, config.port)
    except (OSError, RosbridgeError) as exc:
        hint = (
            "Start your submission first: `make run` is enough for teach mode, and "
            "`make demo` is needed for follow mode."
        )
        if detect_host().is_wsl:
            hint += (
                " On WSL, the runtime must be in the *same* distro as this driver: "
                "127.0.0.1 inside WSL is not Windows' 127.0.0.1."
            )
        raise DriverError(
            f"could not reach a Project 3 runtime at {config.host}:{config.port} ({exc}). {hint}"
        ) from exc


def run(config: DriverConfig, urdf_text: str, *, port: str | None, baud: int) -> int:
    """Open everything, wire it together, and run until interrupted."""

    try:
        limits = urdf_limits(urdf_text)
    except UrdfError as exc:
        raise DriverError(f"urdf/rx200.urdf is not usable: {exc}") from exc

    bridge = connect(config)
    try:
        arm = Arm.open(port, baud, urdf_limits=limits, require_all=config.require_all)
    except HardwareError as exc:
        bridge.close()
        raise DriverError(str(exc)) from exc
    except Exception:
        bridge.close()
        raise

    driver = Driver(arm, bridge, config)
    try:
        _report(arm, config)
        if config.load_urdf:
            version = load_description(bridge, urdf_text)
            print(f"loaded urdf/rx200.urdf into the runtime as robot_description version {version}")
        driver.prepare_arm()
        signal.signal(signal.SIGINT, driver.request_stop)
        signal.signal(signal.SIGTERM, driver.request_stop)
        return driver.run()
    finally:
        arm.close()
        bridge.close()


def run_teach(config: DriverConfig, urdf_text: str, *, port: str | None, baud: int) -> int:
    """Teach mode: the physical arm drives the runtime's kinematics.

    Never writes a servo, so it needs no limit intersection and no torque
    decision -- only the URDF, so the runtime has the matching robot.
    """

    try:
        limits = urdf_limits(urdf_text)
    except UrdfError as exc:
        raise DriverError(f"urdf/rx200.urdf is not usable: {exc}") from exc

    bridge = connect(config)
    try:
        # Teach mode writes nothing, but it still needs the limits: what it
        # publishes must be inside them (see TeachDriver.publishable).
        arm = Arm.open(port, baud, urdf_limits=limits, require_all=config.require_all)
    except HardwareError as exc:
        bridge.close()
        raise DriverError(str(exc)) from exc
    except Exception:
        bridge.close()
        raise

    teacher = TeachDriver(arm, bridge, config)
    try:
        _report(arm, config, teach=True)
        if config.load_urdf:
            version = load_description(bridge, urdf_text)
            print(f"loaded urdf/rx200.urdf into the runtime as robot_description version {version}")
        signal.signal(signal.SIGINT, teacher.request_stop)
        signal.signal(signal.SIGTERM, teacher.request_stop)
        return teacher.run()
    finally:
        arm.close()
        bridge.close()


def _report(arm: Arm, config: DriverConfig, *, teach: bool = False) -> None:
    host = detect_host()
    print(f"host {host.label}; port {arm.port.port} at {arm.port.baud} baud")
    for note in wsl_notes(host):
        print(f"  note: {note}")
    print(f"{'joint':<14} {'ID':>3} {'model':<12} {'present':>9}  effective limit")
    print("-" * 68)
    for name, state in arm.states.items():
        limit = arm.limits.get(name)
        print(
            f"{name:<14} {state.servo.dxl_id:>3} {state.model_name:<12} "
            f"{state.present:>+9.4f}  {limit if limit else '-'}"
        )
    for joint, why in arm.out_of_range.items():
        print(f"  OUT OF RANGE: {joint} rests at {why} -- it will not be commanded")
    if teach:
        print("  TEACH MODE: read-only on the arm; it publishes /joint_states to the runtime")
        return
    skipped = arm.skipped()
    if skipped:
        for name, reason in skipped.items():
            print(f"  not commanded: {name} -- {reason}")
    mode = []
    if config.dry_run:
        mode.append("DRY RUN (no servo writes)")
    mode.append("torque will be enabled" if config.enable_torque else "torque left as found")
    print(f"  {'; '.join(mode)}; slew limit {config.max_rate:g} rad/s")
