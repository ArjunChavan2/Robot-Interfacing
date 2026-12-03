#!/usr/bin/env python3
"""Drive a real RX200 from your Project 3 runtime. No ROS 2 required.

Start your submission first (`make demo` in your submission directory), then:

    python3 tools/drive.py --dry-run -v     # see what it would command
    python3 tools/drive.py --enable-torque  # actually move the arm

`--dry-run` touches no servo: it connects, reads, and prints the goals it
would send. Run that first, every time you change something.

Without `--enable-torque` the driver still writes goal positions but does not
energise the servos, so a limp arm stays limp. That is the safe default: you
decide when the arm is allowed to move.
"""

from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver import driver as drv  # noqa: E402
from rx200_driver.dxl.serial_port import DEFAULT_BAUD, SerialError  # noqa: E402

DEFAULT_URDF = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "urdf", "rx200.urdf"
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    runtime = parser.add_argument_group("the Project 3 runtime")
    runtime.add_argument("--host", default="127.0.0.1", help="rosbridge host (default 127.0.0.1)")
    runtime.add_argument("--port", type=int, default=9095, help="rosbridge port (default 9095)")
    runtime.add_argument("--urdf", default=DEFAULT_URDF, help="URDF to load (default urdf/rx200.urdf)")
    runtime.add_argument(
        "--no-load-urdf",
        action="store_true",
        help="do not set robot_description; use whatever robot is already loaded",
    )
    runtime.add_argument(
        "--source",
        choices=("joint_states", "trajectory"),
        default="joint_states",
        help="where setpoints come from. 'joint_states' follows whatever publishes that topic "
        "(needs your joint_state_publisher, so `make demo`). 'trajectory' takes setpoints from "
        "/joint_trajectory and publishes the MEASURED arm on /joint_states, which closes the "
        "loop on real hardware and works with a bare `make run`. Use 'trajectory' to play an "
        "FSM choreography on the arm: otherwise the FSM advances as soon as the *simulation* "
        "arrives and the real arm only twitches.",
    )

    hardware = parser.add_argument_group("the arm")
    hardware.add_argument("--serial-port", help="serial device (default: ttyDXL, then ttyUSB0, ttyUSB1)")
    hardware.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"bus baud (default {DEFAULT_BAUD})")
    hardware.add_argument(
        "--allow-missing",
        action="store_true",
        help="start even if some servos do not answer (commands only those that did)",
    )

    safety = parser.add_argument_group("safety")
    safety.add_argument(
        "--dry-run", action="store_true", help="write nothing to any servo; just print the goals"
    )
    safety.add_argument(
        "--enable-torque",
        action="store_true",
        help="energise the servos so the arm actually moves (off by default)",
    )
    safety.add_argument(
        "--max-rate",
        type=float,
        default=0.5,
        help="per-joint slew limit in rad/s (default 0.5). Raise only once a move looks right.",
    )
    safety.add_argument("--rate", type=float, default=20.0, help="control loop rate in Hz (default 20)")
    safety.add_argument(
        "--stall-load",
        type=float,
        default=40.0,
        help="park a joint pulling more than this %% of max torque without moving "
        "(default 40; 0 disables). A jammed servo pushes until it overheats.",
    )
    safety.add_argument(
        "--stall-seconds",
        type=float,
        default=1.0,
        help="how long that must persist before parking the joint (default 1.0)",
    )
    safety.add_argument(
        "--no-lift-clear",
        action="store_true",
        help="do not lift the arm out of its holder at startup. The holder blocks base "
        "rotation while the arm is folded into it, so the waist then stays locked.",
    )
    safety.add_argument(
        "--lift-timeout",
        type=float,
        default=15.0,
        help="seconds allowed for the clearing lift (default 15)",
    )
    safety.add_argument(
        "--profile-velocity", type=int, default=60, help="servo profile velocity (default 60; 0 = unlimited)"
    )
    safety.add_argument(
        "--profile-acceleration", type=int, default=20, help="servo profile acceleration (default 20)"
    )
    parser.add_argument("-v", "--verbose", action="store_true", help="print every commanded goal")
    args = parser.parse_args(argv)

    if args.rate <= 0:
        parser.error("--rate must be positive")
    if args.max_rate <= 0:
        parser.error("--max-rate must be positive")

    try:
        with open(args.urdf, encoding="utf-8") as handle:
            urdf_text = handle.read()
    except OSError as exc:
        print(f"error: could not read {args.urdf}: {exc}", file=sys.stderr)
        return 2

    config = drv.DriverConfig(
        host=args.host,
        port=args.port,
        rate=args.rate,
        max_rate=args.max_rate,
        profile_velocity=args.profile_velocity,
        profile_acceleration=args.profile_acceleration,
        stall_load=args.stall_load,
        stall_seconds=args.stall_seconds,
        source=args.source,
        load_urdf=not args.no_load_urdf,
        lift_clear=not args.no_lift_clear,
        lift_timeout=args.lift_timeout,
        enable_torque=args.enable_torque and not args.dry_run,
        dry_run=args.dry_run,
        verbose=args.verbose,
        require_all=not args.allow_missing,
    )

    try:
        return drv.run(config, urdf_text, port=args.serial_port, baud=args.baud)
    except (drv.DriverError, SerialError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
