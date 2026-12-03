#!/usr/bin/env python3
"""Watch the real arm's measured joint positions next to the runtime's.

Read-only on the arm: it never writes a servo, so it is safe to run while
`tools/drive.py` is driving, and safe to run on a torque-off arm you are
moving by hand.

    python3 tools/monitor.py                 # just the arm
    python3 tools/monitor.py --compare       # arm vs the runtime's /joint_states

`--compare` is the useful one while tuning: it shows commanded-versus-actual
per joint, which is how you spot a joint that is fighting a limit, a shadow
pair that disagrees, or a sign convention that is backwards.

This tool reads `/joint_states` but never publishes it. In a `make demo`
runtime the student's own `joint_state_publisher` owns that topic, and a
second publisher would fight it.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.driver import JOINT_STATES, joint_state_targets  # noqa: E402
from rx200_driver.dxl.serial_port import DEFAULT_BAUD, SerialError  # noqa: E402
from rx200_driver.hardware import Arm, HardwareError  # noqa: E402
from rx200_driver.host import detect_host, wsl_notes  # noqa: E402
from rx200_driver.rosbridge import Rosbridge, RosbridgeError  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--serial-port", help="serial device (default: ttyDXL, then ttyUSB0, ttyUSB1)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"bus baud (default {DEFAULT_BAUD})")
    parser.add_argument("--rate", type=float, default=5.0, help="sample rate in Hz (default 5)")
    parser.add_argument("--compare", action="store_true", help="also show the runtime's /joint_states")
    parser.add_argument("--host", default="127.0.0.1", help="rosbridge host (with --compare)")
    parser.add_argument("--port", type=int, default=9095, help="rosbridge port (with --compare)")
    parser.add_argument("--degrees", action="store_true", help="print degrees instead of radians")
    args = parser.parse_args(argv)

    if args.rate <= 0:
        parser.error("--rate must be positive")

    host = detect_host()
    print(f"host {host.label}")
    for note in wsl_notes(host):
        print(f"  note: {note}")

    bridge = None
    try:
        arm = Arm.open(args.serial_port, args.baud, require_all=False)
    except (HardwareError, SerialError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    try:
        if args.compare:
            try:
                bridge = Rosbridge(args.host, args.port)
                bridge.subscribe(JOINT_STATES, "sensor_msgs/JointState")
            except (OSError, RosbridgeError) as exc:
                print(f"error: could not reach the runtime at {args.host}:{args.port} ({exc})", file=sys.stderr)
                return 1

        names = list(arm.states)
        unit = "deg" if args.degrees else "rad"
        scale = (lambda v: math.degrees(v)) if args.degrees else (lambda v: v)
        header = f"{'joint':<14} {'measured (' + unit + ')':>16}"
        if args.compare:
            header += f" {'runtime (' + unit + ')':>16} {'difference':>12}"
        print(f"\n{header}\nCtrl-C to stop")

        period = 1.0 / args.rate
        while True:
            measured = arm.read_positions()
            commanded: dict[str, float] = {}
            if bridge is not None:
                message = bridge.latest(JOINT_STATES)
                if message is not None:
                    commanded, _ = joint_state_targets(message, names)
            print("-" * len(header))
            for name in names:
                actual = measured.get(name)
                row = f"{name:<14} " + (f"{scale(actual):>+16.4f}" if actual is not None else f"{'-':>16}")
                if args.compare:
                    want = commanded.get(name)
                    if want is None:
                        row += f" {'-':>16} {'-':>12}"
                    elif actual is None:
                        row += f" {scale(want):>+16.4f} {'-':>12}"
                    else:
                        row += f" {scale(want):>+16.4f} {scale(want - actual):>+12.4f}"
                print(row)
            time.sleep(period)
    except KeyboardInterrupt:
        return 0
    finally:
        arm.close()
        if bridge is not None:
            bridge.close()


if __name__ == "__main__":
    raise SystemExit(main())
