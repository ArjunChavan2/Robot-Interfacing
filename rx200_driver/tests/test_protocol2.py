"""Protocol 2.0 encoder/decoder tests, including Robotis's documented packets."""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.dxl import protocol2 as p  # noqa: E402


class TestCrc(unittest.TestCase):
    def test_known_vector(self) -> None:
        # The PING packet for ID 1 documented in the Robotis e-manual ends
        # with CRC 0x4E19, little-endian on the wire as 19 4E.
        body = bytes.fromhex("ff fff d00".replace(" ", ""))  # placeholder, unused
        del body
        self.assertEqual(p.crc16(bytes.fromhex("fffffd0001030001")), 0x4E19)


class TestBuild(unittest.TestCase):
    def test_ping_id1(self) -> None:
        """Robotis e-manual: PING to ID 1."""

        self.assertEqual(
            p.build(1, p.PING).hex(" "),
            "ff ff fd 00 01 03 00 01 19 4e",
        )

    def test_rejects_bad_id(self) -> None:
        with self.assertRaises(p.ProtocolError):
            p.build(0xFF, p.PING)

    def test_length_counts_instruction_and_crc(self) -> None:
        packet = p.build(3, p.WRITE, (116).to_bytes(2, "little") + (2048).to_bytes(4, "little"))
        length = int.from_bytes(packet[5:7], "little")
        self.assertEqual(length, len(packet) - 7)
        self.assertEqual(length, 6 + 3)


class TestStuffing(unittest.TestCase):
    def test_stuffs_header_pattern(self) -> None:
        self.assertEqual(p.stuff(bytes([0xFF, 0xFF, 0xFD, 0x01])), bytes([0xFF, 0xFF, 0xFD, 0xFD, 0x01]))

    def test_leaves_other_data_alone(self) -> None:
        for raw in (b"", b"\x00\x01\x02", b"\xff\xfd", b"\xff\xff\xfe"):
            self.assertEqual(p.stuff(raw), raw)

    def test_stuffs_trailing_pattern(self) -> None:
        self.assertEqual(p.stuff(b"\xff\xff\xfd"), b"\xff\xff\xfd\xfd")

    def test_stuffs_long_ff_run(self) -> None:
        # FF FF FF FD still contains FF FF FD at offset 1.
        self.assertEqual(p.stuff(b"\xff\xff\xff\xfd"), b"\xff\xff\xff\xfd\xfd")

    def test_roundtrip(self) -> None:
        for raw in (
            b"",
            b"\xff\xff\xfd",
            b"\xff\xff\xfd\x01\xff\xff\xfd",
            b"\xff\xff\xff\xfd\x00",
            bytes(range(256)),
        ):
            self.assertEqual(p.unstuff(p.stuff(raw)), raw, raw.hex(" "))


def _status(dxl_id: int, error: int, params: bytes) -> bytes:
    body = p.stuff(params)
    packet = bytearray(p.HEADER)
    packet.append(dxl_id)
    packet += (len(body) + 4).to_bytes(2, "little")
    packet.append(p.STATUS)
    packet.append(error)
    packet += body
    packet += p.crc16(packet).to_bytes(2, "little")
    return bytes(packet)


class TestFindStatus(unittest.TestCase):
    def test_decodes_ping_reply(self) -> None:
        raw = _status(1, 0, bytes([0x06, 0x04, 0x26]))
        status, consumed = p.find_status(raw)
        self.assertEqual(consumed, len(raw))
        assert status is not None
        self.assertEqual((status.dxl_id, status.error), (1, 0))
        self.assertEqual(status.params, bytes([0x06, 0x04, 0x26]))

    def test_waits_for_more_bytes(self) -> None:
        raw = _status(1, 0, b"\x00\x08\x00\x00")
        for cut in range(1, len(raw)):
            status, consumed = p.find_status(raw[:cut])
            self.assertIsNone(status)
            self.assertEqual(consumed, 0, f"cut={cut}")

    def test_skips_leading_garbage(self) -> None:
        raw = b"\x11\x22" + _status(2, 0, b"\x00")
        status, consumed = p.find_status(raw)
        self.assertIsNone(status)
        self.assertEqual(consumed, 2)
        status, consumed = p.find_status(raw[2:])
        assert status is not None
        self.assertEqual(status.dxl_id, 2)

    def test_keeps_possible_split_header(self) -> None:
        status, consumed = p.find_status(b"\x01\x02\x03\xff\xff\xfd")
        self.assertIsNone(status)
        self.assertEqual(consumed, 3)

    def test_crc_mismatch_raises(self) -> None:
        raw = bytearray(_status(1, 0, b"\x00"))
        raw[-1] ^= 0xFF
        with self.assertRaises(p.ProtocolError):
            p.find_status(bytes(raw))

    def test_status_error_field(self) -> None:
        raw = _status(5, 0x81, b"")
        status, _ = p.find_status(raw)
        assert status is not None
        with self.assertRaises(p.StatusError) as caught:
            status.raise_for_error()
        self.assertIn("servo 5", str(caught.exception))

    def test_decodes_stuffed_params(self) -> None:
        raw = _status(1, 0, b"\xff\xff\xfd\x07")
        status, _ = p.find_status(raw)
        assert status is not None
        self.assertEqual(status.params, b"\xff\xff\xfd\x07")


if __name__ == "__main__":
    unittest.main()
