#!/usr/bin/env python3
"""Read-only bring-up probe for the RX200 bus.

Pings a range of servo IDs, then reads each found servo's model, operating
mode, torque flag, hardware-error byte and present position. It issues no
writes at all, so it is safe to run on a powered, torque-enabled arm: nothing
here can make the arm move.

    python3 tools/scan.py
    python3 tools/scan.py --port /dev/ttyUSB0 --baud 1000000 --ids 1-20
"""

from __future__ import annotations

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.dxl import bus as dxl  # noqa: E402
from rx200_driver.host import detect_host, wsl_notes  # noqa: E402
from rx200_driver.dxl.serial_port import (  # noqa: E402
    DEFAULT_BAUD,
    SerialError,
    SerialPort,
    latency_timer_path,
    read_latency_timer,
)

COMMON_BAUDS = (1_000_000, 57_600, 115_200, 2_000_000, 3_000_000, 4_000_000, 9_600)
MODE_NAMES = {
    dxl.MODE_CURRENT: "current",
    dxl.MODE_VELOCITY: "velocity",
    dxl.MODE_POSITION: "position",
    dxl.MODE_EXTENDED_POSITION: "extended position",
    dxl.MODE_PWM: "pwm",
}


def parse_ids(text: str) -> list[int]:
    ids: list[int] = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            low, high = part.split("-", 1)
            ids.extend(range(int(low), int(high) + 1))
        else:
            ids.append(int(part))
    return [i for i in ids if 0 <= i <= 253]


def describe(bus: dxl.Bus, found: list[dxl.PingResult]) -> None:
    print(f"\n{'ID':>3}  {'model':<12} {'fw':>3}  {'mode':<18} {'torque':<6} {'err':>4}  position")
    print("-" * 74)
    for result in found:
        fields = []
        for label, reader in (
            ("mode", lambda: MODE_NAMES.get(bus.read_int(result.dxl_id, dxl.ADDR_OPERATING_MODE, 1), "?")),
            ("torque", lambda: "on" if bus.read_int(result.dxl_id, dxl.ADDR_TORQUE_ENABLE, 1) else "off"),
            ("err", lambda: f"0x{bus.read_int(result.dxl_id, dxl.ADDR_HARDWARE_ERROR, 1):02x}"),
            ("pos", lambda: bus.read_int(result.dxl_id, dxl.ADDR_PRESENT_POSITION, 4, signed=True)),
        ):
            try:
                fields.append(reader())
            except (dxl.BusError, SerialError) as exc:
                fields.append(f"<{type(exc).__name__}>")
        mode, torque, err, pos = fields
        if isinstance(pos, int):
            radians = (pos - 2048) * 2.0 * math.pi / 4096.0
            position = f"{pos:>5} ticks = {radians:+.4f} rad = {math.degrees(radians):+8.2f} deg"
        else:
            position = str(pos)
        print(
            f"{result.dxl_id:>3}  {result.model_name:<12} {result.firmware:>3}  "
            f"{str(mode):<18} {str(torque):<6} {str(err):>4}  {position}"
        )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    # `--serial-port` is the name every tool here uses for the device, because
    # the others also take a `--port` for the rosbridge TCP port. `--port` is
    # accepted as an alias since this tool has no network port to confuse it
    # with.
    parser.add_argument(
        "--serial-port",
        "--port",
        dest="serial_port",
        help="serial device (default: first of /dev/ttyDXL, /dev/ttyUSB0, /dev/ttyUSB1)",
    )
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"bus baud rate (default {DEFAULT_BAUD})")
    parser.add_argument("--ids", default="1-15", help="IDs to ping, e.g. '1-15' or '1,2,4,6' (default 1-15)")
    parser.add_argument("--timeout", type=float, default=0.05, help="per-ping timeout in seconds (default 0.05)")
    parser.add_argument(
        "--try-bauds",
        action="store_true",
        help="if nothing answers, retry the scan at other common baud rates",
    )
    args = parser.parse_args(argv)

    ids = parse_ids(args.ids)
    if not ids:
        parser.error(f"--ids {args.ids!r} selected no valid servo IDs (valid range 0-253)")
    host = detect_host()
    print(f"host {host.label}")
    for note in wsl_notes(host):
        print(f"  note: {note}")
    bauds = [args.baud]
    if args.try_bauds:
        bauds += [b for b in COMMON_BAUDS if b != args.baud]

    for baud in bauds:
        try:
            port = SerialPort(args.serial_port, baud)
        except SerialError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2
        with port:
            latency = read_latency_timer(port.port)
            print(f"port {port.port} at {baud} baud, FTDI latency_timer = {latency if latency is not None else '?'} ms")
            if latency is not None and latency > 2:
                print(
                    f"  note: {latency} ms of read latency will cap the control loop. To lower it:\n"
                    f"    echo 1 | sudo tee {latency_timer_path(port.port)}"
                )
            bus = dxl.Bus(port, timeout=args.timeout)
            print(f"pinging IDs {ids[0]}-{ids[-1]} ...")
            found = bus.scan(ids)
            if found:
                print(f"found {len(found)} servo(s)")
                describe(bus, found)
                return 0
            print("no servos answered")
    print(
        "\nNothing on the bus. Check, in order:\n"
        "  1. the 12 V supply is plugged into the arm and switched on\n"
        "  2. the U2D2's 3-pin cable reaches the arm's first servo\n"
        "  3. the baud rate (try --try-bauds)\n"
        "  4. `lsusb | grep 0403` shows the FTDI chip",
        file=sys.stderr,
    )
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
