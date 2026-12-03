#!/usr/bin/env python3
"""Hand-guide the real arm and watch your Project 3 kinematics follow it.

This is the mode that works with a plain `make run`, which is all a
submission is actually required to provide. Your `make demo`,
`joint_state_publisher` and `finite_state_machine` are recommended but
ungraded, and the starter ships `make demo` as a stub that exits 1 -- so
nothing guarantees your runtime publishes `/joint_states`. Here the driver
publishes it, which is exactly what the course contract expects of an
external client, and your graded nodes do the rest.

    # in your submission:
    make run
    # here:
    python3 tools/teach.py

Then move the arm with your hands. Your `robot_state_publisher` produces
`/tf` and your `robot_world_state_publisher` produces `/xform_world` from
the real arm's pose, so a viewer shows the real robot.

This tool is **read-only on the hardware**: it never writes a servo and
never enables torque. For the arm to be movable by hand its torque must be
off -- which it is by default on power-up. If torque is on, relax the arm
onto a rest *before* disabling it, because an unpowered arm falls.

Do not run this while your own `joint_state_publisher` is running. Both
would publish `/joint_states`, each message replaces the joint state, and
the one that wrote last would win.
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
    parser.add_argument("--host", default="127.0.0.1", help="rosbridge host (default 127.0.0.1)")
    parser.add_argument("--port", type=int, default=9095, help="rosbridge port (default 9095)")
    parser.add_argument("--urdf", default=DEFAULT_URDF, help="URDF to load (default urdf/rx200.urdf)")
    parser.add_argument(
        "--no-load-urdf",
        action="store_true",
        help="do not set robot_description; use whatever robot is already loaded",
    )
    parser.add_argument("--serial-port", help="serial device (default: ttyDXL, then ttyUSB0, ttyUSB1)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"bus baud (default {DEFAULT_BAUD})")
    parser.add_argument(
        "--rate",
        type=float,
        default=10.0,
        help="publish rate in Hz (default 10, matching the course reference)",
    )
    parser.add_argument(
        "--allow-missing",
        action="store_true",
        help="start even if some servos do not answer (publishes only those that did)",
    )
    parser.add_argument("-v", "--verbose", action="store_true", help="print every published pose")
    args = parser.parse_args(argv)

    if args.rate <= 0:
        parser.error("--rate must be positive")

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
        load_urdf=not args.no_load_urdf,
        enable_torque=False,  # teach mode must never energise the arm
        dry_run=False,
        verbose=args.verbose,
        require_all=not args.allow_missing,
    )

    try:
        return drv.run_teach(config, urdf_text, port=args.serial_port, baud=args.baud)
    except (drv.DriverError, SerialError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
