#!/usr/bin/env python3
"""Record the arm's pose while you move it by hand, and name what it settled at.

Read-only on the hardware: it never writes a servo and never enables torque,
so the arm must already be limp (torque off, as it is on power-up) for you to
move it.

    python3 tools/pose.py --watch                 # live, one line per sample
    python3 tools/pose.py --record 90             # log for 90 s, then summarise
    python3 tools/pose.py --record 90 --json out.json

`--record` is for capturing a pose you can only reach by hand: lift the arm
somewhere, hold it still, and the summary reports every pose it held still at,
with the time it was there. That is how you turn "here, like this" into joint
numbers you can put in an FSM table or a startup move.

It needs no Project 3 runtime; it talks only to the arm.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.dxl.serial_port import DEFAULT_BAUD, SerialError  # noqa: E402
from rx200_driver.hardware import Arm, HardwareError  # noqa: E402

#: A sample within this of the running mean counts as "still", in radians.
STILL_EPSILON = 0.02
#: How long the arm must hold still for a pose to be worth reporting.
SETTLE_SECONDS = 1.0


def spread(samples: list[dict[str, float]], joints: list[str]) -> float:
    """The largest per-joint peak-to-peak range across `samples`."""

    worst = 0.0
    for joint in joints:
        values = [s[joint] for s in samples if joint in s]
        if values:
            worst = max(worst, max(values) - min(values))
    return worst


def mean_pose(samples: list[dict[str, float]], joints: list[str]) -> dict[str, float]:
    out: dict[str, float] = {}
    for joint in joints:
        values = [s[joint] for s in samples if joint in s]
        if values:
            out[joint] = sum(values) / len(values)
    return out


def format_pose(pose: dict[str, float], joints: list[str], degrees: bool = False) -> str:
    parts = []
    for joint in joints:
        if joint in pose:
            value = math.degrees(pose[joint]) if degrees else pose[joint]
            parts.append(f"{joint}={value:+.4f}")
    return " ".join(parts)


class SettleTracker:
    """Groups consecutive still samples into held poses."""

    def __init__(self, joints: list[str]) -> None:
        self.joints = joints
        self.window: list[tuple[float, dict[str, float]]] = []
        self.held: list[tuple[float, float, dict[str, float]]] = []  # start, duration, pose

    def add(self, when: float, pose: dict[str, float]) -> None:
        self.window.append((when, pose))
        samples = [p for _, p in self.window]
        if spread(samples, self.joints) <= STILL_EPSILON:
            return
        # The arm moved. Drop the sample that broke the hold before closing
        # the window out, or it drags the reported pose towards wherever the
        # arm was heading.
        self.window.pop()
        self._flush()
        self.window = [(when, pose)]

    def _flush(self) -> None:
        if len(self.window) < 2:
            return
        start, end = self.window[0][0], self.window[-1][0]
        duration = end - start
        if duration >= SETTLE_SECONDS:
            self.held.append((start, duration, mean_pose([p for _, p in self.window], self.joints)))

    def finish(self) -> list[tuple[float, float, dict[str, float]]]:
        self._flush()
        return self.held


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--watch", action="store_true", help="print samples until interrupted")
    mode.add_argument("--record", type=float, metavar="SECONDS", help="record for this long, then summarise")
    parser.add_argument("--serial-port", help="serial device (default: ttyDXL, then ttyUSB0, ttyUSB1)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"bus baud (default {DEFAULT_BAUD})")
    parser.add_argument("--rate", type=float, default=5.0, help="sample rate in Hz (default 5)")
    parser.add_argument("--degrees", action="store_true", help="print degrees instead of radians")
    parser.add_argument("--json", metavar="PATH", help="write the settled poses to this file as JSON")
    args = parser.parse_args(argv)

    if args.rate <= 0:
        parser.error("--rate must be positive")
    if args.record is not None and args.record <= 0:
        parser.error("--record must be positive")

    try:
        arm = Arm.open(args.serial_port, args.baud, require_all=False)
    except (HardwareError, SerialError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    try:
        joints = list(arm.states)
        torque = arm.read_torque()
        energised = sorted(name for name, on in torque.items() if on)
        if energised:
            print(
                f"warning: torque is ON for {', '.join(energised)} -- you cannot move those by hand.",
                file=sys.stderr,
            )
        else:
            print("torque is off on every joint; the arm is free to move by hand")

        unit = "deg" if args.degrees else "rad"
        print(f"sampling {len(joints)} joints at {args.rate:g} Hz, in {unit}")
        if args.record is not None:
            print(f"recording for {args.record:g}s -- move the arm now\n")
        else:
            print("Ctrl-C to stop\n")

        tracker = SettleTracker(joints)
        period = 1.0 / args.rate
        started = time.monotonic()
        deadline = started + args.record if args.record is not None else float("inf")

        while time.monotonic() < deadline:
            loop = time.monotonic()
            pose = arm.read_positions()
            if pose:
                elapsed = loop - started
                tracker.add(elapsed, pose)
                print(f"  t={elapsed:6.1f}s  {format_pose(pose, joints, args.degrees)}")
            time.sleep(max(0.0, period - (time.monotonic() - loop)))

        held = tracker.finish()
        print(f"\n{'='*70}\nheld {len(held)} distinct pose(s) for at least {SETTLE_SECONDS:g}s:\n")
        for index, (start, duration, pose) in enumerate(held, 1):
            print(f"[{index}] t={start:.1f}s for {duration:.1f}s")
            print(f"    {format_pose(pose, joints, args.degrees)}")
        if args.json:
            payload = [
                {"start_s": round(s, 2), "duration_s": round(d, 2),
                 "positions": {j: round(v, 5) for j, v in p.items()}}
                for s, d, p in held
            ]
            with open(args.json, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, indent=2)
            print(f"\nwrote {args.json}")
        return 0
    except KeyboardInterrupt:
        held = tracker.finish()
        print(f"\nheld {len(held)} pose(s); rerun with --record to summarise cleanly")
        return 0
    finally:
        arm.close()


if __name__ == "__main__":
    raise SystemExit(main())
