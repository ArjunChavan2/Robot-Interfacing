"""Rosbridge client tests, against a real socket server in this process.

Nothing here is mocked at the Python level: every test stands up a listening
socket on an ephemeral port and speaks newline-delimited JSON to it, so the
framing itself is under test. That is the point -- the bugs this client has to
avoid are framing bugs (a line split across many TCP segments, a line near
1 MiB) and liveness bugs (a wait that never ends), and neither shows up if the
transport is faked out.

`project3/spec/FK_API.md` requires every hop to carry lines of at least 1 MiB,
because a URDF crosses the wire as one JSON string, so the megabyte tests below
are contract tests, not stress tests.
"""

from __future__ import annotations

import json
import os
import queue
import socket
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rx200_driver.rosbridge import Rosbridge, RosbridgeError, RosbridgeTimeout  # noqa: E402

# One line comfortably over the 1 MiB the spec requires, in each direction.
BIG = 1_200_000


class _Connection:
    """One accepted client socket, with a lock so the test and the gateway's
    own reader can both write to it."""

    def __init__(self, sock: socket.socket) -> None:
        self.sock = sock
        self.lock = threading.Lock()
        self.topics: set[str] = set()

    def send_line(self, message: dict) -> None:
        self.send_raw(json.dumps(message).encode("utf-8") + b"\n")

    def send_raw(self, data: bytes) -> None:
        with self.lock:
            try:
                self.sock.sendall(data)
            except OSError:
                pass

    def send_chunked(self, data: bytes, chunk: int = 97, delay: float = 0.0) -> None:
        """Deliver `data` in many small writes, to prove the client reassembles."""

        for start in range(0, len(data), chunk):
            self.send_raw(data[start : start + chunk])
            if delay:
                time.sleep(delay)


class FakeGateway:
    """A minimal rosbridge gateway: enough of the protocol for these tests.

    `services` maps a service name to a function of `args`; a name in `defer`
    is instead parked on `calls` so a test can answer two outstanding calls in
    whatever order it likes.
    """

    def __init__(self) -> None:
        self._listener = socket.socket()
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind(("127.0.0.1", 0))
        self._listener.listen(8)
        self._listener.settimeout(0.2)
        self.port = self._listener.getsockname()[1]
        self.services: dict[str, object] = {}
        self.defer: set[str] = set()
        self.calls: "queue.Queue[tuple[_Connection, dict]]" = queue.Queue()
        self.received: list[dict] = []
        self.connections: list[_Connection] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._accepter = threading.Thread(target=self._accept_loop, daemon=True)
        self._accepter.start()

    # -- plumbing ----------------------------------------------------------

    def _accept_loop(self) -> None:
        while not self._stop.is_set():
            try:
                sock, _ = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            conn = _Connection(sock)
            with self._lock:
                self.connections.append(conn)
            thread = threading.Thread(target=self._serve, args=(conn,), daemon=True)
            self._threads.append(thread)
            thread.start()

    def _serve(self, conn: _Connection) -> None:
        try:
            conn.sock.settimeout(0.2)
        except OSError:
            # The gateway was torn down between accept() and here. Nothing to
            # serve, and raising would print a traceback from a daemon thread
            # in an otherwise passing run.
            return
        buffer = bytearray()
        while not self._stop.is_set():
            try:
                chunk = conn.sock.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                return
            if not chunk:
                return
            buffer.extend(chunk)
            while True:
                newline = buffer.find(b"\n")
                if newline < 0:
                    break
                raw = bytes(buffer[:newline])
                del buffer[: newline + 1]
                if not raw.strip():
                    continue
                self._handle(conn, json.loads(raw.decode("utf-8")))

    def _handle(self, conn: _Connection, message: dict) -> None:
        op = message.get("op")
        if op == "subscribe":
            conn.topics.add(message["topic"])
            conn.send_line(
                {
                    "op": "status",
                    "level": "info",
                    "msg": f"subscribed to {message['topic']}",
                    "id": message.get("id"),
                }
            )
        # Recorded only once the request has been acted on, so that a test
        # waiting for the subscribe to appear knows the status line is already
        # on the wire. `send_chunked` writes a line in pieces, and a status
        # line landing between two of those pieces would corrupt the frame --
        # an artifact of this stub, which a real gateway's single writer
        # cannot produce.
        with self._lock:
            self.received.append(message)
        if op == "call_service":
            service = message.get("service")
            if service in self.defer:
                self.calls.put((conn, message))
                return
            handler = self.services.get(service)
            values = handler(message.get("args")) if callable(handler) else {}
            self.respond(conn, message, values)

    # -- what the tests drive it with --------------------------------------

    def respond(self, conn: _Connection, call: dict, values: dict, result: bool = True) -> None:
        conn.send_line(
            {
                "op": "service_response",
                "service": call.get("service"),
                "id": call.get("id"),
                "values": values,
                "result": result,
                "status": "",
            }
        )

    def publish(self, topic: str, msg: object, **kwargs: object) -> None:
        for conn in list(self.connections):
            payload = json.dumps({"op": "publish", "topic": topic, "msg": msg}).encode() + b"\n"
            if kwargs:
                conn.send_chunked(payload, **kwargs)  # type: ignore[arg-type]
            else:
                conn.send_raw(payload)

    def drop_clients(self) -> None:
        for conn in list(self.connections):
            try:
                conn.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            conn.sock.close()

    def stop(self) -> None:
        self._stop.set()
        self.drop_clients()
        try:
            self._listener.close()
        except OSError:
            pass
        self._accepter.join(timeout=1.0)


class GatewayTestCase(unittest.TestCase):
    def setUp(self) -> None:
        self.gateway = FakeGateway()
        self.addCleanup(self.gateway.stop)

    def connect(self, timeout: float = 2.0) -> Rosbridge:
        ros = Rosbridge(port=self.gateway.port, timeout=timeout)
        self.addCleanup(ros.close)
        return ros

    def await_connection(self) -> _Connection:
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if self.gateway.connections:
                return self.gateway.connections[0]
            time.sleep(0.005)
        self.fail("the gateway never accepted a connection")

    def await_subscribed(self, topic: str) -> _Connection:
        """Wait until the gateway has handled the subscribe and acked it."""

        conn = self.await_connection()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if any(
                m.get("op") == "subscribe" and m.get("topic") == topic
                for m in list(self.gateway.received)
            ):
                return conn
            time.sleep(0.005)
        self.fail(f"the gateway never saw a subscribe for {topic}")


class TestServiceCalls(GatewayTestCase):
    def test_call_returns_the_whole_response(self) -> None:
        self.gateway.services["/param_server/get_param"] = lambda args: {
            "value": args["name"].upper(),
            "version": 3,
        }
        with self.connect() as ros:
            reply = ros.call_service("/param_server/get_param", {"name": "robot_description"})
        self.assertEqual(reply["op"], "service_response")
        self.assertIs(reply["result"], True)
        self.assertEqual(reply["values"], {"value": "ROBOT_DESCRIPTION", "version": 3})
        self.assertEqual(reply["status"], "")

    def test_ids_are_unique_per_call(self) -> None:
        self.gateway.services["/echo"] = lambda args: {"echo": args}
        with self.connect() as ros:
            ros.call_service("/echo", 1)
            ros.call_service("/echo", 2)
        ids = [m["id"] for m in self.gateway.received if m.get("op") == "call_service"]
        self.assertEqual(len(ids), 2)
        self.assertEqual(len(set(ids)), 2)

    def test_interleaved_calls_return_to_the_right_caller(self) -> None:
        """Two outstanding calls, answered in reverse order.

        Correlation has to be by `id`; a client that simply took the next
        response off the wire would hand each caller the other's reply.
        """

        self.gateway.defer.add("/slow")
        ros = self.connect()
        results: dict[str, object] = {}
        errors: list[BaseException] = []

        def call(tag: str, value: int) -> None:
            try:
                results[tag] = ros.call_service("/slow", {"n": value}, timeout=3.0)
            except BaseException as exc:  # noqa: BLE001 - reported below
                errors.append(exc)

        threads = [
            threading.Thread(target=call, args=("first", 1)),
            threading.Thread(target=call, args=("second", 2)),
        ]
        for thread in threads:
            thread.start()

        parked = [self.gateway.calls.get(timeout=2.0), self.gateway.calls.get(timeout=2.0)]
        self.assertNotEqual(parked[0][1]["id"], parked[1][1]["id"])
        for conn, call_message in reversed(parked):  # answer out of order
            self.gateway.respond(conn, call_message, {"n": call_message["args"]["n"]})

        for thread in threads:
            thread.join(timeout=3.0)
            self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(results["first"]["values"], {"n": 1})
        self.assertEqual(results["second"]["values"], {"n": 2})

    def test_unrelated_traffic_before_the_response(self) -> None:
        """Publishes and statuses may arrive while a call is outstanding."""

        self.gateway.defer.add("/slow")
        ros = self.connect()
        ros.subscribe("/joint_states", "sensor_msgs/JointState")
        box: list[object] = []
        thread = threading.Thread(
            target=lambda: box.append(ros.call_service("/slow", {}, timeout=3.0))
        )
        thread.start()
        conn, call_message = self.gateway.calls.get(timeout=2.0)
        conn.send_line({"op": "status", "level": "info", "msg": "noise"})
        self.gateway.publish("/joint_states", {"position": [0.1]})
        self.gateway.respond(conn, call_message, {"ok": True})
        thread.join(timeout=3.0)
        self.assertFalse(thread.is_alive())
        self.assertEqual(box[0]["values"], {"ok": True})
        self.assertEqual(ros.latest("/joint_states"), {"position": [0.1]})

    def test_timeout_when_nothing_answers(self) -> None:
        self.gateway.defer.add("/never")
        with self.connect() as ros:
            started = time.monotonic()
            with self.assertRaises(RosbridgeTimeout):
                ros.call_service("/never", {}, timeout=0.3)
            self.assertLess(time.monotonic() - started, 2.0)
            # A timeout is recoverable: the connection is still usable.
            self.assertTrue(ros.connected)

    def test_timeout_is_a_rosbridge_error(self) -> None:
        self.assertTrue(issubclass(RosbridgeTimeout, RosbridgeError))


class TestTopics(GatewayTestCase):
    def test_latest_wait_and_count(self) -> None:
        with self.connect() as ros:
            ros.subscribe("/joint_states", "sensor_msgs/JointState")
            self.assertIsNone(ros.latest("/joint_states"))
            self.assertEqual(ros.message_count("/joint_states"), 0)
            self.await_connection()

            self.gateway.publish("/joint_states", {"position": [1.0]})
            self.assertEqual(ros.wait_for_message("/joint_states", timeout=2.0), {"position": [1.0]})
            self.assertEqual(ros.latest("/joint_states"), {"position": [1.0]})
            self.assertEqual(ros.message_count("/joint_states"), 1)

            # `latest` peeks: it must not consume, and must not block.
            self.assertEqual(ros.latest("/joint_states"), {"position": [1.0]})

            self.gateway.publish("/joint_states", {"position": [2.0]})
            self.assertEqual(ros.wait_for_message("/joint_states", timeout=2.0), {"position": [2.0]})
            self.assertEqual(ros.message_count("/joint_states"), 2)

    def test_latest_keeps_only_the_newest(self) -> None:
        """A control loop wants the newest state, not a backlog of old ones."""

        with self.connect() as ros:
            ros.subscribe("/joint_states", "sensor_msgs/JointState")
            self.await_connection()
            for index in range(50):
                self.gateway.publish("/joint_states", {"position": [float(index)]})
            deadline = time.monotonic() + 2.0
            while ros.message_count("/joint_states") < 50 and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(ros.message_count("/joint_states"), 50)
            self.assertEqual(ros.latest("/joint_states"), {"position": [49.0]})

    def test_unknown_topic_is_empty_not_an_error(self) -> None:
        with self.connect() as ros:
            self.assertIsNone(ros.latest("/nothing_here"))
            self.assertEqual(ros.message_count("/nothing_here"), 0)

    def test_wait_for_message_times_out(self) -> None:
        with self.connect() as ros:
            ros.subscribe("/joint_states", "sensor_msgs/JointState")
            started = time.monotonic()
            with self.assertRaises(RosbridgeTimeout):
                ros.wait_for_message("/joint_states", timeout=0.3)
            self.assertLess(time.monotonic() - started, 2.0)

    def test_wait_for_message_does_not_repeat_itself(self) -> None:
        with self.connect() as ros:
            ros.subscribe("/joint_states", "sensor_msgs/JointState")
            self.await_connection()
            self.gateway.publish("/joint_states", {"position": [1.0]})
            ros.wait_for_message("/joint_states", timeout=2.0)
            with self.assertRaises(RosbridgeTimeout):
                ros.wait_for_message("/joint_states", timeout=0.3)

    def test_advertise_and_publish_reach_the_gateway(self) -> None:
        with self.connect() as ros:
            ros.advertise("/joint_states", "sensor_msgs/JointState")
            ros.publish("/joint_states", {"name": ["waist"], "position": [0.5]})
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                ops = [m.get("op") for m in self.gateway.received]
                if "publish" in ops:
                    break
                time.sleep(0.005)
        ops = [(m.get("op"), m.get("topic")) for m in self.gateway.received]
        self.assertIn(("advertise", "/joint_states"), ops)
        self.assertIn(("publish", "/joint_states"), ops)
        published = next(m for m in self.gateway.received if m.get("op") == "publish")
        self.assertEqual(published["msg"], {"name": ["waist"], "position": [0.5]})


class TestFraming(GatewayTestCase):
    def test_megabyte_line_from_the_gateway(self) -> None:
        """A URDF arrives as one JSON string, so one line can approach 1 MiB."""

        urdf = "u" * BIG
        self.gateway.services["/param_server/get_param"] = lambda args: {
            "value": urdf,
            "version": 1,
        }
        with self.connect() as ros:
            reply = ros.call_service(
                "/param_server/get_param", {"name": "robot_description"}, timeout=10.0
            )
        self.assertEqual(len(reply["values"]["value"]), BIG)
        self.assertEqual(reply["values"]["value"], urdf)

    def test_megabyte_line_to_the_gateway(self) -> None:
        urdf = "d" * BIG
        self.gateway.services["/param_server/set_param"] = lambda args: {
            "length": len(args["value"])
        }
        with self.connect() as ros:
            reply = ros.call_service(
                "/param_server/set_param",
                {"name": "robot_description", "value": urdf},
                timeout=10.0,
            )
        self.assertEqual(reply["values"], {"length": BIG})

    def test_megabyte_publish_in_both_directions(self) -> None:
        payload = {"data": "x" * BIG}
        with self.connect() as ros:
            ros.subscribe("/big", "std_msgs/String")
            self.await_connection()
            ros.publish("/big", payload)
            self.gateway.publish("/big", payload)
            message = ros.wait_for_message("/big", timeout=10.0)
        self.assertEqual(len(message["data"]), BIG)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            inbound = [m for m in self.gateway.received if m.get("op") == "publish"]
            if inbound:
                self.assertEqual(len(inbound[0]["msg"]["data"]), BIG)
                return
            time.sleep(0.01)
        self.fail("the gateway never received the megabyte publish")

    def test_line_split_across_many_tiny_chunks(self) -> None:
        """TCP gives no framing: one logical line may arrive in 97-byte pieces."""

        with self.connect() as ros:
            ros.subscribe("/joint_states", "sensor_msgs/JointState")
            self.await_subscribed("/joint_states")
            self.gateway.publish(
                "/joint_states",
                {"name": [f"joint_{i}" for i in range(40)], "position": list(range(40))},
                chunk=97,
                delay=0.001,
            )
            message = ros.wait_for_message("/joint_states", timeout=5.0)
        self.assertEqual(message["position"], list(range(40)))
        self.assertEqual(message["name"][-1], "joint_39")

    def test_two_lines_in_one_chunk(self) -> None:
        with self.connect() as ros:
            ros.subscribe("/t", "std_msgs/String")
            conn = self.await_connection()
            first = json.dumps({"op": "publish", "topic": "/t", "msg": 1}).encode() + b"\n"
            second = json.dumps({"op": "publish", "topic": "/t", "msg": 2}).encode() + b"\n"
            conn.send_raw(first + second + b"\n")  # plus a blank line, which is ignorable
            deadline = time.monotonic() + 2.0
            while ros.message_count("/t") < 2 and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(ros.message_count("/t"), 2)
            self.assertEqual(ros.latest("/t"), 2)


class TestLifecycle(GatewayTestCase):
    def test_context_manager_closes(self) -> None:
        with self.connect() as ros:
            self.assertTrue(ros.connected)
        self.assertFalse(ros.connected)

    def test_double_close_is_safe(self) -> None:
        ros = self.connect()
        ros.close()
        ros.close()
        ros.close()
        self.assertFalse(ros.connected)

    def test_close_is_prompt(self) -> None:
        ros = self.connect()
        started = time.monotonic()
        ros.close()
        self.assertLess(time.monotonic() - started, 3.0)

    def test_use_after_close_raises(self) -> None:
        ros = self.connect()
        ros.close()
        with self.assertRaises(RosbridgeError):
            ros.publish("/joint_states", {})
        with self.assertRaises(RosbridgeError):
            ros.call_service("/anything", {}, timeout=0.3)

    def test_close_while_a_wait_is_pending(self) -> None:
        """close() from another thread must wake the waiter, not leave it hanging."""

        ros = self.connect()
        outcome: list[BaseException | None] = []

        def waiter() -> None:
            try:
                ros.wait_for_message("/joint_states", timeout=30.0)
                outcome.append(None)
            except BaseException as exc:  # noqa: BLE001 - inspected below
                outcome.append(exc)

        thread = threading.Thread(target=waiter)
        ros.subscribe("/joint_states", "sensor_msgs/JointState")
        thread.start()
        time.sleep(0.2)
        started = time.monotonic()
        ros.close()
        thread.join(timeout=3.0)
        self.assertFalse(thread.is_alive(), "wait_for_message hung past close()")
        self.assertLess(time.monotonic() - started, 3.0)
        self.assertIsInstance(outcome[0], RosbridgeError)
        self.assertNotIsInstance(outcome[0], RosbridgeTimeout)

    def test_close_while_a_service_call_is_pending(self) -> None:
        self.gateway.defer.add("/never")
        ros = self.connect()
        outcome: list[BaseException | None] = []

        def caller() -> None:
            try:
                ros.call_service("/never", {}, timeout=30.0)
                outcome.append(None)
            except BaseException as exc:  # noqa: BLE001
                outcome.append(exc)

        thread = threading.Thread(target=caller)
        thread.start()
        self.gateway.calls.get(timeout=2.0)
        ros.close()
        thread.join(timeout=3.0)
        self.assertFalse(thread.is_alive(), "call_service hung past close()")
        self.assertIsInstance(outcome[0], RosbridgeError)

    def test_runtime_dying_mid_stream_surfaces_an_error(self) -> None:
        """The driver must be told the runtime went away, not block on it."""

        with self.connect() as ros:
            ros.subscribe("/joint_states", "sensor_msgs/JointState")
            self.await_connection()
            self.gateway.drop_clients()
            started = time.monotonic()
            with self.assertRaises(RosbridgeError) as caught:
                ros.wait_for_message("/joint_states", timeout=30.0)
            self.assertLess(time.monotonic() - started, 3.0)
            self.assertNotIsInstance(caught.exception, RosbridgeTimeout)
            self.assertFalse(ros.connected)

    def test_connect_failure_is_a_rosbridge_error(self) -> None:
        spare = socket.socket()
        spare.bind(("127.0.0.1", 0))
        port = spare.getsockname()[1]
        spare.close()  # nothing is listening there now
        with self.assertRaises(RosbridgeError):
            Rosbridge(port=port, timeout=0.5)

    def test_reader_thread_does_not_outlive_close(self) -> None:
        before = {t.name for t in threading.enumerate()}
        ros = self.connect()
        ros.close()
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            live = {t.name for t in threading.enumerate()} - before
            if not any(name.startswith("rx200-rosbridge-reader") for name in live):
                return
            time.sleep(0.01)
        self.fail("the reader thread is still running after close()")


if __name__ == "__main__":
    unittest.main()
