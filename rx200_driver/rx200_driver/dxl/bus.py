"""A half-duplex DYNAMIXEL bus: ping, read, write, sync read, sync write.

One `Bus` owns one serial port. The bus is half duplex and every servo shares
it, so every call here is request-then-collect-replies against a deadline.
Nothing is threaded: the driver calls this from a single control loop.
"""

from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Iterable, Mapping, Protocol, Sequence

from . import protocol2 as p

# X-series control table (XL430, XM430: identical at the addresses we use).
ADDR_MODEL_NUMBER = 0
ADDR_OPERATING_MODE = 11
ADDR_HOMING_OFFSET = 20
ADDR_TORQUE_ENABLE = 64
ADDR_HARDWARE_ERROR = 70
ADDR_PROFILE_ACCELERATION = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132

MODE_CURRENT = 0
MODE_VELOCITY = 1
MODE_POSITION = 3
MODE_EXTENDED_POSITION = 4
MODE_PWM = 16

# Model numbers we expect on an RX200, for a friendlier scan report.
MODEL_NAMES = {
    1020: "XL430-W250",
    1060: "XL330-M077",
    1070: "XL330-M288",
    1030: "XM430-W350",
    1040: "XM430-W210",
    1120: "XM540-W270",
    1130: "XM540-W150",
    350: "XL320",
}

DEFAULT_TIMEOUT = 0.05


class Transport(Protocol):
    """What `Bus` needs from a port, so the mock can stand in for hardware."""

    def write(self, data: bytes) -> None: ...
    def read_until(self, deadline: float, chunk: int = ...) -> bytes: ...
    def flush_input(self) -> None: ...


class BusError(Exception):
    """A bus transaction failed."""


class Timeout(BusError):
    """No reply arrived before the deadline."""


@dataclass(frozen=True)
class PingResult:
    dxl_id: int
    model_number: int
    firmware: int

    @property
    def model_name(self) -> str:
        return MODEL_NAMES.get(self.model_number, f"model {self.model_number}")


class Bus:
    def __init__(self, transport: Transport, timeout: float = DEFAULT_TIMEOUT) -> None:
        self.transport = transport
        self.timeout = timeout
        self._buffer = bytearray()

    # -- packet plumbing ------------------------------------------------

    def _collect(self, deadline: float) -> p.Status | None:
        """Return the next status packet, or None at the deadline."""

        while True:
            status, consumed = self._decode_buffered()
            if status is not None:
                return status
            del consumed  # already applied by _decode_buffered
            if time.monotonic() >= deadline:
                return None
            data = self.transport.read_until(deadline)
            if data:
                self._buffer += data

    def _decode_buffered(self) -> tuple[p.Status | None, int]:
        while True:
            try:
                status, consumed = p.find_status(bytes(self._buffer))
            except p.ProtocolError:
                # Corrupt packet: drop the header we were looking at and
                # resynchronise on the next one rather than wedging.
                del self._buffer[:4]
                continue
            if consumed:
                del self._buffer[:consumed]
            if status is not None:
                return status, consumed
            return None, consumed

    def _transact(self, packet: bytes, expected: int, timeout: float | None = None) -> list[p.Status]:
        self._buffer.clear()
        self.transport.flush_input()
        self.transport.write(packet)
        if expected == 0:
            return []
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        replies: list[p.Status] = []
        while len(replies) < expected:
            status = self._collect(deadline)
            if status is None:
                break
            replies.append(status)
        return replies

    # -- transactions ---------------------------------------------------

    def ping(self, dxl_id: int, timeout: float | None = None) -> PingResult:
        replies = self._transact(p.build(dxl_id, p.PING), 1, timeout)
        if not replies:
            raise Timeout(f"servo {dxl_id} did not answer PING")
        status = replies[0].raise_for_error()
        if len(status.params) < 3:
            raise BusError(f"servo {dxl_id}: short PING reply {status.params.hex(' ')}")
        return PingResult(
            dxl_id=status.dxl_id,
            model_number=int.from_bytes(status.params[0:2], "little"),
            firmware=status.params[2],
        )

    def scan(self, ids: Iterable[int], timeout: float | None = None) -> list[PingResult]:
        """Ping each id in turn. Read-only, and safe on a powered arm."""

        found = []
        for dxl_id in ids:
            try:
                found.append(self.ping(dxl_id, timeout))
            except (Timeout, BusError):
                continue
        return found

    def read(self, dxl_id: int, address: int, length: int, timeout: float | None = None) -> bytes:
        params = address.to_bytes(2, "little") + length.to_bytes(2, "little")
        replies = self._transact(p.build(dxl_id, p.READ, params), 1, timeout)
        if not replies:
            raise Timeout(f"servo {dxl_id} did not answer READ at {address}")
        status = replies[0].raise_for_error()
        if len(status.params) != length:
            raise BusError(
                f"servo {dxl_id}: READ at {address} returned {len(status.params)} bytes, wanted {length}"
            )
        return status.params

    def read_int(self, dxl_id: int, address: int, length: int, *, signed: bool = False) -> int:
        return int.from_bytes(self.read(dxl_id, address, length), "little", signed=signed)

    def write(self, dxl_id: int, address: int, value: bytes, *, expect_status: bool = True) -> None:
        packet = p.build(dxl_id, p.WRITE, address.to_bytes(2, "little") + value)
        replies = self._transact(packet, 1 if expect_status else 0)
        if expect_status:
            if not replies:
                raise Timeout(f"servo {dxl_id} did not acknowledge WRITE at {address}")
            replies[0].raise_for_error()

    def write_int(
        self, dxl_id: int, address: int, value: int, length: int, *, signed: bool = False, expect_status: bool = True
    ) -> None:
        self.write(dxl_id, address, value.to_bytes(length, "little", signed=signed), expect_status=expect_status)

    def sync_write(self, address: int, length: int, values: Mapping[int, bytes]) -> None:
        """Write the same field on many servos in one packet.

        Broadcast instructions draw no status packets, which is exactly why
        this is the right shape for a 10 Hz command loop.
        """

        if not values:
            return
        params = bytearray(address.to_bytes(2, "little") + length.to_bytes(2, "little"))
        for dxl_id, value in values.items():
            if len(value) != length:
                raise BusError(f"servo {dxl_id}: sync_write value is {len(value)} bytes, wanted {length}")
            params.append(dxl_id)
            params += value
        self._transact(p.build(p.BROADCAST_ID, p.SYNC_WRITE, bytes(params)), 0)

    def sync_read(
        self, address: int, length: int, ids: Sequence[int], timeout: float | None = None
    ) -> dict[int, bytes]:
        """Read the same field from many servos in one transaction.

        Servos answer one after another, so a missing servo costs only its own
        slot. Returns what did answer; the caller decides whether that is
        enough.
        """

        if not ids:
            return {}
        params = address.to_bytes(2, "little") + length.to_bytes(2, "little") + bytes(ids)
        packet = p.build(p.BROADCAST_ID, p.SYNC_READ, params)
        # Each servo answers in sequence, so allow the whole set a window.
        window = (self.timeout if timeout is None else timeout) * max(1, len(ids))
        replies = self._transact(packet, len(ids), window)
        out: dict[int, bytes] = {}
        for status in replies:
            if status.error or len(status.params) != length:
                continue
            out[status.dxl_id] = status.params
        return out
