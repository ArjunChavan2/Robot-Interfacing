#!/usr/bin/env python3
"""Disable holding torque so the arm can be moved by hand.

    python3 tools/relax.py --yes                     # every joint
    python3 tools/relax.py --joints waist --yes      # just the waist

**A relaxed arm falls.** The servos are geared and have no brakes, so every
joint except the waist is holding the arm's weight. Support the arm, or
lower it onto a rest, *before* relaxing it. The waist is the one safe
exception: it rotates about the vertical axis and carries no weight, so
relaxing it alone lets you turn the base without the arm moving at all.

Because of that, `--yes` is required. There is no interactive prompt: this
is the one operation where you want to be holding the arm at the moment it
happens, not reading a question.

The reverse is `tools/drive.py --enable-torque`, or just let the driver
energise the arm when it next runs. Nothing here moves a joint; it only
stops them resisting you.
"""

from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.dxl import bus as dxl  # noqa: E402
from rx200_driver.dxl.serial_port import DEFAULT_BAUD, SerialError  # noqa: E402
from rx200_driver.hardware import Arm, HardwareError  # noqa: E402

#: The only joint that carries no weight, so the only one that is safe to
#: relax without supporting the arm first.
WEIGHTLESS = {"waist"}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--serial-port", help="serial device (default: ttyDXL, then ttyUSB0, ttyUSB1)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"bus baud (default {DEFAULT_BAUD})")
    parser.add_argument(
        "--joints",
        help="comma-separated joints to relax (default: all). Relaxing only `waist` is the "
        "safe case: it carries no weight.",
    )
    parser.add_argument(
        "--yes",
        action="store_true",
        help="required. Confirms you are supporting the arm, or that it is resting.",
    )
    args = parser.parse_args(argv)

    try:
        arm = Arm.open(args.serial_port, args.baud, require_all=False)
    except (HardwareError, SerialError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    try:
        wanted = list(arm.states) if not args.joints else [j.strip() for j in args.joints.split(",") if j.strip()]
        unknown = [j for j in wanted if j not in arm.states]
        if unknown:
            print(f"error: no such joint(s): {', '.join(unknown)}. Known: {', '.join(arm.states)}",
                  file=sys.stderr)
            return 2

        print("pose now: " + " ".join(f"{j}={v:+.4f}" for j, v in sorted(arm.read_positions().items())))
        bearing_weight = sorted(set(wanted) - WEIGHTLESS)
        if not args.yes:
            print(
                "\nrefusing without --yes.\n"
                + (
                    f"  Relaxing {', '.join(bearing_weight)} lets the arm fall under its own\n"
                    "  weight. Support it or rest it first, then re-run with --yes.\n"
                    if bearing_weight
                    else "  (Relaxing only the waist is safe: it carries no weight.)\n"
                ),
                file=sys.stderr,
            )
            return 1

        for joint in wanted:
            arm.bus.write_int(arm.states[joint].servo.dxl_id, dxl.ADDR_TORQUE_ENABLE, 0, 1)
        torque = arm.read_torque()
        still_on = sorted(j for j, on in torque.items() if on)
        print(f"relaxed: {', '.join(wanted)}")
        print(f"still holding: {', '.join(still_on) if still_on else 'nothing -- the whole arm is limp'}")
        print("pose now: " + " ".join(f"{j}={v:+.4f}" for j, v in sorted(arm.read_positions().items())))
        return 0
    finally:
        arm.close()


if __name__ == "__main__":
    raise SystemExit(main())
