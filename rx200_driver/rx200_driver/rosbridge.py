"""A self-contained rosbridge client: raw TCP, newline-delimited JSON, no deps.

The RX200 driver is an *external* client of a student's (or the reference's)
Project 1-3 runtime: it connects to `127.0.0.1:9095`, subscribes to
`/joint_trajectory`, publishes `/joint_states`, and calls parameter-server
services. Nothing else. So this file deliberately duplicates a little of what
`student_tests/rosbridge_client.py` and the grader's own client do rather than
importing either: students clone just this folder, with none of the rest of the
course repository and nothing from PyPI, and it still has to run.

Two design points are worth spelling out, because getting either wrong is a
real bug and not a style preference:

**Lines can be a megabyte.** A URDF travels the wire as one JSON *string*,
inside a `/param_server/set_param` request and again inside the `get_param`
reply. `project3/spec/FK_API.md` makes this normative: "every hop MUST carry
lines of at least 1 MiB ... A fixed 64 KiB line buffer will fail; read until
the newline, growing the buffer as needed." The PR2's description alone is
about 110 KiB. So the reader below accumulates into a growing `bytearray` and
only splits on `\n`; the 64 KiB figure appears solely as the `recv()` chunk
size, which is a syscall-sizing choice and has nothing to do with line length.
The one hard ceiling is `MAX_LINE` (4 MiB), the bound the shared
`spec/ROSBRIDGE_PROTOCOL.md` already lets an implementation reject at.

**Reads happen on a background thread.** The driver runs a servo loop: every
tick it wants the newest `/joint_states`-style state it has, right now, and it
must never block on the network to get it. A single-threaded client can only
offer "read the next message", which couples the loop's period to the
runtime's publish rate. Instead one daemon thread drains the socket forever and
keeps, per subscribed topic, the *latest* message plus a count of how many have
arrived. `latest()` is then a non-blocking peek under a lock, and
`message_count()` lets a caller notice that the runtime has gone quiet (stale
state) without any timing heuristics.

Every wait has a deadline and raises `RosbridgeTimeout`; a runtime that dies
mid-stream surfaces as `RosbridgeError` on the next wait rather than hanging
forever.

    with Rosbridge() as ros:
        reply = ros.call_service("/param_server/get_param", {"name": "robot_description"})
        assert reply["result"] is True, reply
        ros.subscribe("/joint_trajectory", "trajectory_msgs/JointTrajectory")
        setpoint = ros.latest("/joint_trajectory")      # None until one arrives
"""

from __future__ import annotations

import itertools
import json
import socket
import threading
import time
from typing import Any

__all__ = ["Rosbridge", "RosbridgeError", "RosbridgeTimeout"]

#: `recv()` request size. Not a line-length limit -- see the module docstring.
_CHUNK = 65536

#: How long the reader blocks in one `recv()` before looking at `_closed`
#: again. It bounds how long `close()` can take, nothing else.
_POLL = 0.2

_ids = itertools.count(1)


class RosbridgeError(Exception):
    """The connection failed, or the peer broke the protocol."""


class RosbridgeTimeout(RosbridgeError):
    """A wait reached its deadline. Subclass, so `except RosbridgeError` covers it."""


class _TopicState:
    """What the reader thread keeps for one subscribed topic.

    `count` only ever increases, so a caller can compare counts across two
    control-loop ticks to detect that no new message arrived. `taken` is the
    count `wait_for_message()` last handed out, which is how it tells "a
    message newer than any already returned" from "the same one again".
    """

    __slots__ = ("latest", "count", "taken")

    def __init__(self) -> None:
        self.latest: Any = None
        self.count = 0
        self.taken = 0


class Rosbridge:
    """One TCP/JSON connection to a rosbridge gateway on `127.0.0.1:9095`."""

    #: The largest line this client will accept, matching the bound
    #: `spec/ROSBRIDGE_PROTOCOL.md` permits an implementation to reject at.
    MAX_LINE = 4 * 1024 * 1024

    def __init__(self, host: str = "127.0.0.1", port: int = 9095, timeout: float = 5.0) -> None:
        self._default_timeout = timeout
        try:
            self._socket = socket.create_connection((host, port), timeout=timeout)
        except OSError as exc:
            raise RosbridgeError(f"could not connect to {host}:{port}: {exc}") from exc
        # Nagle would delay a small publish behind an unacknowledged one, which
        # matters for a servo loop sending at 10-100 Hz.
        try:
            self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:  # pragma: no cover - not every platform has it
            pass
        self._socket.settimeout(_POLL)

        self._send_lock = threading.Lock()
        self._condition = threading.Condition()
        self._topics: dict[str, _TopicState] = {}
        self._responses: dict[Any, dict] = {}
        self._pending_calls: set[Any] = set()
        self._buffer = bytearray()
        self._closed = False
        self._error: str | None = None

        self._reader = threading.Thread(
            target=self._read_loop, name="rx200-rosbridge-reader", daemon=True
        )
        self._reader.start()

    # -- lifecycle ---------------------------------------------------------

    def __enter__(self) -> "Rosbridge":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def close(self) -> None:
        """Stop the reader and drop the connection. Idempotent, and never hangs.

        Any wait blocked in another thread is woken and fails with
        `RosbridgeError` rather than sitting out its full timeout. The join is
        bounded because the reader's own `recv()` is bounded by `_POLL`; if the
        thread somehow outlives that it is a daemon and cannot keep the process
        alive.
        """

        with self._condition:
            first = not self._closed
            self._closed = True
            self._condition.notify_all()
        if first:
            try:
                self._socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        try:
            self._socket.close()
        except OSError:
            pass
        if self._reader is not threading.current_thread():
            self._reader.join(timeout=_POLL * 10)

    @property
    def connected(self) -> bool:
        """True while the connection is open and the reader has seen no error."""

        with self._condition:
            return not self._closed and self._error is None

    # -- the reader thread -------------------------------------------------

    def _read_loop(self) -> None:
        try:
            while True:
                with self._condition:
                    if self._closed:
                        return
                try:
                    chunk = self._socket.recv(_CHUNK)
                except socket.timeout:
                    continue
                except OSError as exc:
                    with self._condition:
                        if self._closed:
                            return
                    raise RosbridgeError(f"read failed: {exc}") from exc
                if not chunk:
                    raise RosbridgeError("the runtime closed the connection")
                self._buffer.extend(chunk)
                if len(self._buffer) > self.MAX_LINE and b"\n" not in self._buffer:
                    raise RosbridgeError(
                        f"the runtime sent more than {self.MAX_LINE} bytes with no newline"
                    )
                self._drain_buffer()
        except RosbridgeError as exc:
            self._fail(str(exc))
        except Exception as exc:  # pragma: no cover - defensive
            self._fail(f"reader thread died: {exc!r}")
        finally:
            with self._condition:
                self._closed = True
                self._condition.notify_all()

    def _drain_buffer(self) -> None:
        """Split off every complete line in the buffer and dispatch it.

        The buffer grows to whatever a line needs; only `MAX_LINE` caps it.
        """

        while True:
            newline = self._buffer.find(b"\n")
            if newline < 0:
                return
            raw = bytes(self._buffer[:newline])
            del self._buffer[: newline + 1]
            if not raw.strip():
                continue  # "A blank line may be ignored."
            try:
                message = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, ValueError) as exc:
                raise RosbridgeError(f"the runtime sent invalid JSON: {exc}") from exc
            if not isinstance(message, dict):
                raise RosbridgeError("the runtime sent a JSON value that is not an object")
            self._dispatch(message)

    def _dispatch(self, message: dict) -> None:
        op = message.get("op")
        with self._condition:
            if op == "publish":
                topic = message.get("topic")
                if isinstance(topic, str):
                    state = self._topics.get(topic)
                    if state is None:
                        # The gateway only sends topics we asked for, but a
                        # late message after unsubscribe, or a topic a caller
                        # never registered, should still be kept rather than
                        # dropped on the floor.
                        state = self._topics[topic] = _TopicState()
                    state.latest = message.get("msg")
                    state.count += 1
                    self._condition.notify_all()
            elif op == "service_response":
                call_id = message.get("id")
                try:
                    hashable = call_id in self._pending_calls
                except TypeError:  # an unhashable (list/dict) id: not ours
                    return
                if hashable:
                    self._responses[call_id] = message
                    self._condition.notify_all()
            # `status` and anything else is informational; the driver does not
            # correlate on it, so there is nothing to keep.

    def _fail(self, reason: str) -> None:
        with self._condition:
            if self._error is None and not self._closed:
                self._error = reason
            self._condition.notify_all()

    def _check_live(self) -> None:
        """Raise if the connection is gone. Call with `_condition` held."""

        if self._error is not None:
            raise RosbridgeError(self._error)
        if self._closed:
            raise RosbridgeError("the connection is closed")

    # -- sending -----------------------------------------------------------

    def _send(self, message: dict) -> None:
        with self._condition:
            self._check_live()
        try:
            encoded = json.dumps(message, separators=(",", ":"), allow_nan=False)
        except (TypeError, ValueError) as exc:
            raise RosbridgeError(f"message is not JSON-serializable: {exc}") from exc
        payload = encoded.encode("utf-8") + b"\n"
        # `sendall` loops internally, so a ~1 MiB `set_param` line goes out in
        # as many TCP segments as it takes without any help from us. The socket
        # timeout applies per write attempt, and the send lock keeps two
        # threads' lines from interleaving mid-frame.
        with self._send_lock:
            try:
                self._socket.sendall(payload)
            except OSError as exc:
                raise RosbridgeError(f"send failed: {exc}") from exc

    # -- services ----------------------------------------------------------

    def call_service(self, service: str, args: Any, timeout: float | None = None) -> dict:
        """Call `service` and return its whole `service_response` message.

        Correlation is by the `id` this client generates, not by arrival order:
        the protocol lets unrelated publishes and statuses interleave, and lets
        several calls be outstanding at once, so two concurrent callers each get
        their own reply. Raises `RosbridgeTimeout` if no reply arrives in time.
        """

        call_id = f"rx200-{id(self):x}-{next(_ids)}"
        with self._condition:
            self._check_live()
            self._pending_calls.add(call_id)
        try:
            self._send({"op": "call_service", "service": service, "id": call_id, "args": args})
            deadline = time.monotonic() + self._resolve(timeout)
            with self._condition:
                while True:
                    response = self._responses.pop(call_id, None)
                    if response is not None:
                        return response
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise RosbridgeTimeout(
                            f"no service_response for {service} within "
                            f"{self._resolve(timeout):.2f}s"
                        )
                    self._check_live()
                    self._condition.wait(remaining)
        finally:
            with self._condition:
                self._pending_calls.discard(call_id)
                self._responses.pop(call_id, None)

    # -- topics ------------------------------------------------------------

    def advertise(self, topic: str, msg_type: str) -> None:
        """Register this connection as a publisher of `topic`. Idempotent."""

        self._send({"op": "advertise", "topic": topic, "type": msg_type})

    def publish(self, topic: str, msg: Any) -> None:
        """Publish one message. Fire-and-forget: the protocol acknowledges nothing."""

        self._send({"op": "publish", "topic": topic, "msg": msg})

    def subscribe(self, topic: str, msg_type: str) -> None:
        """Subscribe to `topic`. Returns as soon as the request is on the wire.

        It does not wait for the gateway's informational `status`, so that a
        driver's startup is not held up by it; the topic is registered locally
        first, so no message that arrives before this returns can be lost.
        """

        with self._condition:
            self._topics.setdefault(topic, _TopicState())
        self._send({"op": "subscribe", "topic": topic, "type": msg_type, "id": f"sub-{next(_ids)}"})

    def unsubscribe(self, topic: str) -> None:
        """Stop receiving `topic`. The last message already received is kept."""

        self._send({"op": "unsubscribe", "topic": topic})

    def latest(self, topic: str) -> Any | None:
        """The most recent `msg` seen on `topic`, or None. Never blocks.

        This is what a control loop calls each tick. It does not consume: two
        calls with no new message in between return the same object. Pair it
        with `message_count()` to tell "unchanged" from "stale".
        """

        with self._condition:
            state = self._topics.get(topic)
            return None if state is None else state.latest

    def message_count(self, topic: str) -> int:
        """How many messages have arrived on `topic` since subscribing."""

        with self._condition:
            state = self._topics.get(topic)
            return 0 if state is None else state.count

    def wait_for_message(self, topic: str, timeout: float | None = None) -> Any:
        """Block until a message newer than any this method already returned.

        "Newer" is tracked per topic by this method alone; `latest()` is a peek
        and does not consume, so mixing the two is safe. Raises
        `RosbridgeTimeout` on the deadline, or `RosbridgeError` if the
        connection drops first -- including when another thread calls
        `close()` while this is waiting.
        """

        deadline = time.monotonic() + self._resolve(timeout)
        with self._condition:
            state = self._topics.setdefault(topic, _TopicState())
            while True:
                if state.count > state.taken:
                    state.taken = state.count
                    return state.latest
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RosbridgeTimeout(
                        f"no message on {topic} within {self._resolve(timeout):.2f}s"
                    )
                self._check_live()
                self._condition.wait(remaining)

    # -- helpers -----------------------------------------------------------

    def _resolve(self, timeout: float | None) -> float:
        return self._default_timeout if timeout is None else timeout
