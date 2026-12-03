"""Host-platform detection, so error messages can tell you the real fix.

The RX200's U2D2 is a USB serial device, and on Windows Subsystem for Linux a
USB device is not visible to the Linux side until it has been explicitly
attached to it. That failure looks exactly like "the arm is unplugged", so the
driver detects WSL and says the actually-useful thing instead.
"""

from __future__ import annotations

from dataclasses import dataclass
import os
import shutil


@dataclass(frozen=True)
class Host:
    is_wsl: bool
    wsl_version: int  # 1, 2, or 0 when not WSL
    distro: str

    @property
    def label(self) -> str:
        if not self.is_wsl:
            return "native Linux"
        return f"WSL{self.wsl_version or '?'}" + (f" ({self.distro})" if self.distro else "")


def _read(path: str) -> str:
    try:
        with open(path, encoding="utf-8", errors="replace") as handle:
            return handle.read()
    except OSError:
        return ""


def detect_host() -> Host:
    """Identify WSL and which version of it.

    WSL1 emulates the Linux syscall interface, so there is no usbip and serial
    ports appear as `/dev/ttyS<N>` mapped from Windows `COM<N>`. WSL2 is a real
    VM with a real kernel, where a USB device must be bound and attached with
    `usbipd` on the Windows side and then shows up as a normal `/dev/ttyUSB0`.
    The two need completely different instructions.
    """

    version_text = _read("/proc/version").lower()
    osrelease = _read("/proc/sys/kernel/osrelease").lower()
    distro = os.environ.get("WSL_DISTRO_NAME", "")
    is_wsl = "microsoft" in version_text or "microsoft" in osrelease or bool(distro)
    if not is_wsl:
        return Host(False, 0, "")
    # WSL2 reports a "WSL2" tag or a 4.19+/5.x+ Microsoft kernel; WSL1 reports
    # a 4.4.0-Microsoft syscall-translation kernel and has no /dev/vsock.
    if "wsl2" in osrelease or "wsl2" in version_text or os.path.exists("/dev/vsock"):
        return Host(True, 2, distro)
    if osrelease.startswith("4.4.0"):
        return Host(True, 1, distro)
    # Unknown WSL flavour: WSL2 is overwhelmingly the common case today.
    return Host(True, 2, distro)


def wsl_serial_help(host: Host) -> str:
    """The WSL-specific recovery steps for "no serial port found"."""

    if host.wsl_version == 1:
        return (
            "You are on WSL1, which cannot use usbip. It maps Windows COM ports to\n"
            "  /dev/ttyS<N>, where N is the COM number: COM4 becomes /dev/ttyS4.\n"
            "  1. In Windows Device Manager, find the U2D2 under Ports (COM & LPT)\n"
            "     and note its COM number.\n"
            "  2. Pass it explicitly, e.g. --serial-port /dev/ttyS4\n"
            "  WSL1's serial emulation does not reliably reach 1 Mbps. If the scan\n"
            "  finds nothing, use WSL2 (`wsl --set-version <distro> 2`) or native Linux."
        )
    return (
        "You are on WSL2, where a USB device must be attached to the VM first.\n"
        "  In an *Administrator* PowerShell on Windows:\n"
        "    winget install usbipd                  # once\n"
        "    usbipd list                            # find the FTDI/U2D2 BUSID\n"
        "    usbipd bind   --busid <BUSID>          # once per device\n"
        "    usbipd attach --wsl --busid <BUSID>    # after every replug/reboot\n"
        "  Then back in WSL: `lsusb | grep 0403` should show the FTDI chip and\n"
        "  /dev/ttyUSB0 should exist. If lsusb shows it but no /dev/ttyUSB0 appears,\n"
        "  load the driver with `sudo modprobe ftdi_sio`."
    )


def wsl_notes(host: Host) -> list[str]:
    """Warnings worth printing on WSL even when things are working."""

    notes: list[str] = []
    if not host.is_wsl:
        return notes
    if host.wsl_version == 2:
        notes.append(
            "WSL2: `usbipd attach` does not survive a replug, a Windows reboot or "
            "`wsl --shutdown`. Re-attach the U2D2 after any of those."
        )
        if not shutil.which("lsusb"):
            notes.append("WSL2: install usbutils (`sudo apt install usbutils`) to debug USB with lsusb.")
    else:
        notes.append(
            "WSL1: serial timing is emulated and 1 Mbps is unreliable. If the arm "
            "drops packets, move to WSL2 or native Linux."
        )
    notes.append(
        "WSL: the Project 3 runtime and this driver must run in the *same* WSL "
        "distro, because 127.0.0.1:9095 is not shared with Windows by default."
    )
    return notes
