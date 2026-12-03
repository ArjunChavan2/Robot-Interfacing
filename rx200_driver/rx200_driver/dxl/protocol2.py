"""DYNAMIXEL Protocol 2.0 packet encoding and decoding.

Pure functions over `bytes`; no I/O, no third-party dependency. The wire
format is Robotis's "DYNAMIXEL Protocol 2.0":

    FF FF FD 00 | ID | LEN_L LEN_H | INST | PARAM... | CRC_L CRC_H

`LEN` counts the bytes after `LEN_H`: instruction (1) + parameters + CRC (2).
The CRC is CRC-16/IBM (poly 0x8005, init 0x0000, no reflection) over every
byte from the first header byte through the last parameter byte.
"""

from __future__ import annotations

from typing import Iterable, NamedTuple

HEADER = b"\xff\xff\xfd\x00"
BROADCAST_ID = 0xFE

# Instructions.
PING = 0x01
READ = 0x02
WRITE = 0x03
REG_WRITE = 0x04
ACTION = 0x05
FACTORY_RESET = 0x06
REBOOT = 0x08
CLEAR = 0x10
STATUS = 0x55
SYNC_READ = 0x82
SYNC_WRITE = 0x83
BULK_READ = 0x92
BULK_WRITE = 0x93

# Status-packet error codes (low 7 bits; bit 7 is the alert flag).
_ERRORS = {
    0x01: "result fail",
    0x02: "instruction error",
    0x03: "CRC error",
    0x04: "data range error",
    0x05: "data length error",
    0x06: "data limit error",
    0x07: "access error",
}


class ProtocolError(Exception):
    """A packet could not be encoded, or a reply was malformed."""


class StatusError(ProtocolError):
    """A servo answered with a non-zero error field."""

    def __init__(self, dxl_id: int, error: int) -> None:
        self.dxl_id = dxl_id
        self.error = error
        code = error & 0x7F
        name = _ERRORS.get(code, f"unknown error 0x{code:02x}")
        alert = " (hardware alert set; read Hardware Error Status)" if error & 0x80 else ""
        super().__init__(f"servo {dxl_id}: {name}{alert}")


def crc16(data: Iterable[int]) -> int:
    """CRC-16/IBM as Robotis specifies it (poly 0x8005, init 0)."""

    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def stuff(params: bytes) -> bytes:
    """Insert the 0xFD byte-stuffing byte after any FF FF FD in `params`.

    Without this, parameter data that happens to spell the header makes the
    receiver resynchronise mid-packet. Goal-position payloads really can
    contain it, so it is not optional.
    """

    out = bytearray()
    run = 0  # length of the FF FF FD prefix matched so far
    for byte in params:
        out.append(byte)
        if run == 2 and byte == 0xFD:
            out.append(0xFD)
            run = 0
        elif byte == 0xFF:
            run = min(run + 1, 2)
        else:
            run = 0
    return bytes(out)


def unstuff(params: bytes) -> bytes:
    """Remove Protocol 2.0 byte stuffing from received parameter data."""

    out = bytearray()
    i = 0
    while i < len(params):
        if params[i : i + 4] == b"\xff\xff\xfd\xfd":
            out.extend(b"\xff\xff\xfd")
            i += 4
            continue
        out.append(params[i])
        i += 1
    return bytes(out)


def build(dxl_id: int, instruction: int, params: bytes = b"") -> bytes:
    """Encode one instruction packet."""

    if not 0 <= dxl_id <= 0xFE:
        raise ProtocolError(f"servo id out of range: {dxl_id}")
    body = stuff(params)
    length = len(body) + 3
    if length > 0xFFFF:
        raise ProtocolError(f"packet too long: {length} bytes")
    packet = bytearray(HEADER)
    packet.append(dxl_id)
    packet += length.to_bytes(2, "little")
    packet.append(instruction)
    packet += body
    packet += crc16(packet).to_bytes(2, "little")
    return bytes(packet)


class Status(NamedTuple):
    """A decoded status packet."""

    dxl_id: int
    error: int
    params: bytes

    def raise_for_error(self) -> "Status":
        if self.error:
            raise StatusError(self.dxl_id, self.error)
        return self


def find_status(buffer: bytes) -> tuple[Status | None, int]:
    """Decode the first complete status packet in `buffer`.

    Returns `(status, consumed)`. `status` is None when no complete packet is
    present yet; `consumed` is how many leading bytes the caller may discard
    (garbage before a header, or the whole packet once decoded). Leaves a
    partial packet in place so the caller can read more and retry.
    """

    start = buffer.find(HEADER)
    if start < 0:
        # Keep the last 3 bytes: a header may be split across reads.
        return None, max(0, len(buffer) - 3)
    if start > 0:
        return None, start
    if len(buffer) < 7:
        return None, 0
    length = int.from_bytes(buffer[5:7], "little")
    if length < 3:
        raise ProtocolError(f"status packet length too small: {length}")
    total = 7 + length
    if len(buffer) < total:
        return None, 0
    packet = buffer[:total]
    expected = int.from_bytes(packet[total - 2 : total], "little")
    actual = crc16(packet[: total - 2])
    if expected != actual:
        raise ProtocolError(
            f"CRC mismatch: got 0x{expected:04x}, computed 0x{actual:04x}"
        )
    if packet[7] != STATUS:
        raise ProtocolError(f"not a status packet: instruction 0x{packet[7]:02x}")
    return Status(packet[4], packet[8], unstuff(packet[9 : total - 2])), total
