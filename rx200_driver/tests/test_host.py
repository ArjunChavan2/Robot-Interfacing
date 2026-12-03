"""WSL detection and the advice it drives.

These paths cannot be exercised on a native Linux machine, so they are
tested by substituting the files `detect_host` reads. Getting this wrong
costs a student an hour of thinking the arm is broken when it is really
just not attached to the VM, so it is worth testing properly.
"""

from __future__ import annotations

import os
import sys
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver import host as host_module  # noqa: E402
from rx200_driver.host import Host, detect_host, wsl_notes, wsl_serial_help  # noqa: E402

NATIVE_VERSION = "Linux version 6.14.0-37-generic (buildd@ubuntu) #37~24.04.1-Ubuntu SMP"
WSL2_VERSION = "Linux version 5.15.167.4-microsoft-standard-WSL2 (root@build) #1 SMP"
WSL1_VERSION = "Linux version 4.4.0-19041-Microsoft (Microsoft@Microsoft.com)"


def fake_files(mapping: dict[str, str]):
    """Patch host._read and os.path.exists together."""

    def _read(path: str) -> str:
        return mapping.get(path, "")

    def _exists(path: str) -> bool:
        return path in mapping

    return mock.patch.object(host_module, "_read", _read), mock.patch.object(
        host_module.os.path, "exists", _exists
    )


class TestDetectHost(unittest.TestCase):
    def setUp(self) -> None:
        # WSL_DISTRO_NAME alone is enough to flag WSL, so clear it.
        patcher = mock.patch.dict(os.environ, {}, clear=False)
        patcher.start()
        self.addCleanup(patcher.stop)
        os.environ.pop("WSL_DISTRO_NAME", None)

    def _detect(self, mapping: dict[str, str]) -> Host:
        read_patch, exists_patch = fake_files(mapping)
        with read_patch, exists_patch:
            return detect_host()

    def test_native_linux(self) -> None:
        host = self._detect({"/proc/version": NATIVE_VERSION, "/proc/sys/kernel/osrelease": "6.14.0-37-generic"})
        self.assertFalse(host.is_wsl)
        self.assertEqual(host.wsl_version, 0)
        self.assertEqual(host.label, "native Linux")
        self.assertEqual(wsl_notes(host), [])

    def test_wsl2_from_osrelease(self) -> None:
        host = self._detect(
            {
                "/proc/version": WSL2_VERSION,
                "/proc/sys/kernel/osrelease": "5.15.167.4-microsoft-standard-WSL2",
            }
        )
        self.assertTrue(host.is_wsl)
        self.assertEqual(host.wsl_version, 2)
        self.assertIn("WSL2", host.label)

    def test_wsl1_from_microsoft_4_4_kernel(self) -> None:
        host = self._detect(
            {"/proc/version": WSL1_VERSION, "/proc/sys/kernel/osrelease": "4.4.0-19041-Microsoft"}
        )
        self.assertTrue(host.is_wsl)
        self.assertEqual(host.wsl_version, 1)

    def test_distro_env_var_alone_flags_wsl(self) -> None:
        os.environ["WSL_DISTRO_NAME"] = "Ubuntu-24.04"
        host = self._detect({"/proc/version": NATIVE_VERSION, "/proc/sys/kernel/osrelease": "6.1.0"})
        self.assertTrue(host.is_wsl)
        self.assertEqual(host.distro, "Ubuntu-24.04")
        self.assertIn("Ubuntu-24.04", host.label)

    def test_unknown_wsl_flavour_assumes_wsl2(self) -> None:
        host = self._detect(
            {"/proc/version": "Linux version 9.9.9-microsoft-unknown", "/proc/sys/kernel/osrelease": "9.9.9"}
        )
        self.assertEqual(host.wsl_version, 2)

    def test_detection_survives_unreadable_proc(self) -> None:
        host = self._detect({})
        self.assertFalse(host.is_wsl)


class TestAdvice(unittest.TestCase):
    def test_wsl2_help_names_usbipd_steps(self) -> None:
        text = wsl_serial_help(Host(True, 2, "Ubuntu"))
        for expected in ("usbipd list", "usbipd bind", "usbipd attach --wsl", "ftdi_sio"):
            self.assertIn(expected, text)
        self.assertNotIn("ttyS", text)

    def test_wsl1_help_explains_com_port_mapping(self) -> None:
        text = wsl_serial_help(Host(True, 1, "Ubuntu"))
        self.assertIn("/dev/ttyS", text)
        self.assertIn("--serial-port", text)
        self.assertNotIn("usbipd bind", text)

    def test_wsl2_notes_warn_about_reattaching(self) -> None:
        notes = " ".join(wsl_notes(Host(True, 2, "Ubuntu")))
        self.assertIn("attach", notes)
        self.assertIn("same", notes)  # same-distro warning for 127.0.0.1

    def test_wsl1_notes_warn_about_baud(self) -> None:
        notes = " ".join(wsl_notes(Host(True, 1, "Ubuntu")))
        self.assertIn("1 Mbps", notes)

    def test_native_host_gets_no_notes(self) -> None:
        self.assertEqual(wsl_notes(Host(False, 0, "")), [])


class TestSerialPortAdviceIntegration(unittest.TestCase):
    def test_missing_port_on_wsl2_mentions_usbipd(self) -> None:
        from rx200_driver.dxl import serial_port

        with mock.patch.object(serial_port.os.path, "exists", return_value=False), mock.patch.object(
            serial_port, "detect_host", return_value=Host(True, 2, "Ubuntu")
        ):
            with self.assertRaises(serial_port.SerialError) as caught:
                serial_port.find_port()
        self.assertIn("usbipd", str(caught.exception))

    def test_missing_port_on_native_mentions_modprobe(self) -> None:
        from rx200_driver.dxl import serial_port

        with mock.patch.object(serial_port.os.path, "exists", return_value=False), mock.patch.object(
            serial_port, "detect_host", return_value=Host(False, 0, "")
        ):
            with self.assertRaises(serial_port.SerialError) as caught:
                serial_port.find_port()
        message = str(caught.exception)
        self.assertIn("ftdi_sio", message)
        self.assertIn("dialout", message)
        self.assertNotIn("usbipd", message)

    def test_explicit_missing_port_is_named(self) -> None:
        from rx200_driver.dxl import serial_port

        with self.assertRaises(serial_port.SerialError) as caught:
            serial_port.find_port("/dev/definitely-not-here")
        self.assertIn("/dev/definitely-not-here", str(caught.exception))


if __name__ == "__main__":
    unittest.main()
