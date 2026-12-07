"""Raw serial access to the U2D2 using only `os`, `termios` and `select`.

pyserial would do this too, but the whole point of this folder is that it
clones and runs with nothing but a Python 3 standard library, exactly like
the course's other development tools. Linux, WSL2 and (added in this copy,
untested on a real U2D2) macOS, where the FTDI chip needs a custom-baud ioctl.
"""

from __future__ import annotations

import errno
import fcntl
import glob
import os
import select
import struct
import sys
import termios
import time

from ..host import detect_host, wsl_serial_help

# The U2D2 ships configured for 1 Mbps, and that is what the Interbotix motor
# configs use for the RX200.
DEFAULT_BAUD = 1_000_000

# Candidate device nodes, best first. `ttyDXL` is the symlink the Interbotix
# udev rules create; without those rules the FT232H just shows up as ttyUSB0.
DEFAULT_PORTS = ("/dev/ttyDXL", "/dev/ttyUSB0", "/dev/ttyUSB1")
MACOS = sys.platform == "darwin"
IOSSIOSPEED = 0x80045402  # macOS: set any baud rate on an open tty (termios has no B1000000 there)


class SerialError(Exception):
    """The port could not be opened or configured."""


def _baud_constant(baud: int) -> int:
    name = f"B{baud}"
    try:
        return int(getattr(termios, name))
    except AttributeError as exc:
        raise SerialError(
            f"this Python's termios has no {name}; supported rates include "
            "9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000"
        ) from exc


def find_port(explicit: str | None = None) -> str:
    """Return the device node to use, or raise with a readable diagnosis.

    Autodetection deliberately does not guess at `/dev/ttyS*`: a normal Linux
    box has 32 of them whether or not anything is attached, so probing them
    would pick a dummy port. On WSL1, where the U2D2 really does appear as a
    `/dev/ttyS<N>` mapped from a Windows COM port, you must pass it yourself.
    """

    if explicit:
        if not os.path.exists(explicit):
            raise SerialError(f"{explicit} does not exist")
        return explicit
    for candidate in DEFAULT_PORTS + tuple(sorted(glob.glob("/dev/cu.usbserial-*"))):  # the last is macOS
        if os.path.exists(candidate):
            return candidate

    host = detect_host()
    message = [
        "no U2D2 serial port found (looked for " + ", ".join(DEFAULT_PORTS) + ").",
        f"Host looks like: {host.label}.",
    ]
    if host.is_wsl:
        message.append(wsl_serial_help(host))
    else:
        message.append(
            "Check, in order:\n"
            "  1. the micro-USB cable from the U2D2 to this machine\n"
            "  2. `lsusb | grep 0403` shows the FTDI chip\n"
            "  3. `lsmod | grep ftdi_sio`; if absent, `sudo modprobe ftdi_sio`\n"
            "  4. you are in the `dialout` group (`id -nG`)"
        )
    raise SerialError("\n".join(message))


def latency_timer_path(port: str) -> str:
    """The sysfs knob holding the FTDI read-latency timer, in milliseconds."""

    return f"/sys/bus/usb-serial/devices/{os.path.basename(os.path.realpath(port))}/latency_timer"


def read_latency_timer(port: str) -> int | None:
    try:
        with open(latency_timer_path(port)) as handle:
            return int(handle.read().strip())
    except (OSError, ValueError):
        return None


class SerialPort:
    """A raw, non-canonical 8N1 serial port with deadline-based reads."""

    def __init__(self, port: str | None = None, baud: int = DEFAULT_BAUD) -> None:
        self.port = find_port(port)
        self.baud = baud
        try:
            self.fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except PermissionError as exc:
            raise SerialError(
                f"permission denied opening {self.port}. Add yourself to the "
                "`dialout` group (`sudo usermod -aG dialout $USER`) and log out "
                "and back in, or install the Interbotix udev rules."
            ) from exc
        except OSError as exc:
            raise SerialError(f"could not open {self.port}: {exc}") from exc
        try:
            self._saved = termios.tcgetattr(self.fd)
            self._configure(baud)
        except Exception:
            os.close(self.fd)
            raise

    def _configure(self, baud: int) -> None:
        speed = termios.B38400 if MACOS else _baud_constant(baud)  # macOS: real rate set by ioctl below
        # [iflag, oflag, cflag, lflag, ispeed, ospeed, cc]
        cc = list(self._saved[6])
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        attrs = [
            0,  # iflag: no translation, no flow control, no parity checks
            0,  # oflag: no post-processing
            termios.CS8 | termios.CREAD | termios.CLOCAL,
            0,  # lflag: raw, no echo, no signals
            speed,
            speed,
            cc,
        ]
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        if MACOS:
            fcntl.ioctl(self.fd, IOSSIOSPEED, struct.pack("I", baud))
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    # -- lifecycle -----------------------------------------------------

    def __enter__(self) -> "SerialPort":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def close(self) -> None:
        if getattr(self, "fd", None) is None:
            return
        try:
            termios.tcsetattr(self.fd, termios.TCSANOW, self._saved)
        except (termios.error, OSError):
            pass
        try:
            os.close(self.fd)
        finally:
            self.fd = None  # type: ignore[assignment]

    # -- I/O -----------------------------------------------------------

    def flush_input(self) -> None:
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def write(self, data: bytes) -> None:
        view = memoryview(data)
        while view:
            try:
                written = os.write(self.fd, view)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    select.select([], [self.fd], [], 0.5)
                    continue
                raise SerialError(f"write to {self.port} failed: {exc}") from exc
            view = view[written:]
        if MACOS:  # shortcut: the adapter buffers after os.write (tcdrain doesn't wait); a packet sent right after a broadcast write gets no reply. 5 ms fixed it in tests, 2 ms did too.
            time.sleep(0.005)

    def read_until(self, deadline: float, chunk: int = 4096) -> bytes:
        """Read whatever arrives before `deadline` (a `time.monotonic()` value).

        Returns as soon as any bytes are available, so callers drive their own
        packet-completion loop.
        """

        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return b""
        ready, _, _ = select.select([self.fd], [], [], remaining)
        if not ready:
            return b""
        try:
            return os.read(self.fd, chunk)
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                return b""
            raise SerialError(f"read from {self.port} failed: {exc}") from exc
