"""RX200 project panel: one page to run Projects 2-5 on the arm. Standard library only.

    python3 panel/server.py            # then open http://127.0.0.1:8810

The panel is an ordinary client of a project runtime's gateway (default 127.0.0.1:9095), like the driver and
the grader. It draws the arm (forward kinematics of rx200_driver/urdf/rx200.urdf), and publishes /joint_trajectory
setpoints that the driver follows in `make arm`. NOTHING is published unless "Armed" is on (it starts off).
Armed gates this panel only; the driver's --enable-torque is the real gate to the servos, and the 12 V switch
is the only emergency stop.

Tabs: P3 plays an FSM choreography, P4 solves IK for a clicked point, P2 relays Pendularm (its own runtime on
port 9096) onto shoulder/elbow, P5 plans with /plan_motion once Motion-Planning's rrt.py is written.
"""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
sys.path.insert(0, os.path.join(ROOT, "rx200_driver"))
from rx200_driver.rosbridge import Rosbridge, RosbridgeError  # noqa: E402

PORT = int(os.environ.get("PANEL_PORT", "8810"))
HOME = os.environ.get("RX200_REPOS", os.path.dirname(os.path.abspath(ROOT)))  # where the project repos live
URDF_PATH = os.path.join(ROOT, "rx200_driver", "urdf", "rx200.urdf")
ARM = ["waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate"]
EE = "rx200/ee_gripper_link"
MARGIN = 0.05  # rad kept inside each limit before anything is published
STALE_S = 2.0  # /joint_states older than this is no measured pose
PEND_MAP = {"joint1": "shoulder", "joint2": "elbow"}  # Pendularm -> RX200 (assumption: same sign and zero)


# ---- the arm model -------------------------------------------------------------------------------------------

def _mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, 0], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, 0],
            [-sp, cp * sr, cp * cr, 0], [0, 0, 0, 1]]


def _axis(a, q):
    x, y, z = a
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    x, y, z = x / n, y / n, z / n
    c, s, t = math.cos(q), math.sin(q), 1 - math.cos(q)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0], [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0], [0, 0, 0, 1]]


class Arm:
    def __init__(self, urdf_path: str = URDF_PATH) -> None:
        with open(urdf_path, encoding="utf-8") as f:
            self.text = f.read()
        root = ET.fromstring(self.text)
        self.joints, self.limits = {}, {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            ax = j.find("axis")
            lim = j.find("limit")
            name = j.get("name")
            self.joints[j.find("child").get("link")] = (name, j.get("type"), j.find("parent").get("link"), xyz, rpy,
                                                        [float(v) for v in ax.get("xyz").split()] if ax is not None else [1, 0, 0])
            if j.get("type") == "revolute" and lim is not None:
                self.limits[name] = (float(lim.get("lower")), float(lim.get("upper")))
        self.chain, link = [], EE  # root ... ee
        while link in self.joints:
            self.chain.append(link)
            link = self.joints[link][2]
        self.chain.append(link)
        self.chain.reverse()

    def points(self, q: dict) -> list[list[float]]:
        t = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
        out = [[0.0, 0.0, 0.0]]
        for link in self.chain[1:]:
            name, kind, _, xyz, rpy, axis = self.joints[link]
            local = _rpy(*rpy)
            for i in range(3):
                local[i][3] = xyz[i]
            if kind in ("revolute", "continuous"):
                local = _mul(local, _axis(axis, q.get(name, 0.0)))
            t = _mul(t, local)
            out.append([t[0][3], t[1][3], t[2][3]])
        return out

    def clamp(self, q: dict) -> dict:
        return {n: min(self.limits[n][1] - MARGIN, max(self.limits[n][0] + MARGIN, float(v))) for n, v in q.items() if n in self.limits}


# ---- gateway connections ---------------------------------------------------------------------------------------

class Gateway:
    """A lazily (re)connecting rosbridge client; get() is None while the runtime is down."""

    def __init__(self, port: int, subscribe: str | None = "/joint_states") -> None:
        self.port, self.sub, self.client, self.next_try, self.advertised = port, subscribe, None, 0.0, set()
        self.lock = threading.Lock()  # HTTP handler threads and the mirror thread share this gateway

    def get(self) -> Rosbridge | None:
        with self.lock:
            return self._get()

    def _get(self) -> Rosbridge | None:
        if self.client is not None and not self.client.connected:
            self.client = None
        if self.client is None and time.monotonic() >= self.next_try:
            try:
                self.client = Rosbridge(port=self.port, timeout=2.0)
                self.advertised = set()
                if self.sub:
                    self.client.subscribe(self.sub, "sensor_msgs/JointState")
                    self.client.subscribe("/joint_trajectory", "trajectory_msgs/JointTrajectory")
            except RosbridgeError:
                self.client, self.next_try = None, time.monotonic() + 2.0
        return self.client

    def publish(self, topic: str, msg_type: str, msg: dict) -> bool:
        c = self.get()
        if c is None:
            return False
        with self.lock:
            if topic not in self.advertised:
                c.advertise(topic, msg_type)
                self.advertised.add(topic)
        c.publish(topic, msg)
        return True

    def call(self, service: str, args: dict, timeout: float = 15.0) -> dict:
        c = self.get()
        if c is None:
            raise RosbridgeError(f"no runtime on port {self.port}")
        return c.call_service(service, args, timeout)


class Panel:
    def __init__(self) -> None:
        self.arm = Arm()
        self.main, self.pend = Gateway(9095), Gateway(int(os.environ.get("PENDULARM_PORT", "9096")))
        self.armed, self.mirror, self.fsm_name = False, False, None
        self.command: dict[str, float] = {n: 0.0 for n in ARM}
        self.last_error = ""
        self.seen_count, self.seen_at = None, 0.0  # /joint_states count and when it last grew
        threading.Thread(target=self._mirror_loop, daemon=True).start()

    def measured(self) -> dict | None:
        c = self.main.get()
        msg = c.latest("/joint_states") if c else None
        if not msg:
            return None
        n = c.message_count("/joint_states")
        if n != self.seen_count:
            self.seen_count, self.seen_at = n, time.monotonic()
        if time.monotonic() - self.seen_at > STALE_S:  # latest() never expires, so a dead runtime would look live
            return None
        q = {}
        for n, p in zip(msg.get("name", []), msg.get("position", [])):
            if n in ARM and isinstance(p, (int, float)) and not isinstance(p, bool) and math.isfinite(p):
                q[n] = float(p)  # a malformed message must not take the page down
        return q or None

    def _follow_choreography(self) -> None:
        """While a choreography runs it publishes /joint_trajectory itself; show that as the commanded pose."""
        c = self.main.get() if self.fsm_name else None
        msg = c.latest("/joint_trajectory") if c else None
        try:
            running = {n: float(p) for n, p in zip(msg["joint_names"], msg["points"][0]["positions"]) if n in ARM}
        except (TypeError, KeyError, IndexError, ValueError):
            return
        self.command.update(self.arm.clamp(running))

    def send(self, q: dict) -> dict:
        """Clamp, remember as the commanded pose, and publish it only if Armed."""
        # unnamed joints keep where the arm really is, not a stale/zero command
        q = self.arm.clamp({**self.command, **(self.measured() or {}), **q})
        self.command.update(q)
        sent = False
        if self.armed:
            sent = self.main.publish("/joint_trajectory", "trajectory_msgs/JointTrajectory", {
                "joint_names": ARM, "points": [{"positions": [self.command[n] for n in ARM], "velocities": [], "accelerations": [],
                                                "time_from_start": {"sec": 0, "nanosec": 0}}]})
        return {"command": self.command, "sent": sent}

    def _mirror_loop(self) -> None:
        while True:
            time.sleep(0.1)
            try:
                c = self.pend.get() if self.mirror else None
                msg = c.latest("/joint_states") if c else None
                if msg:
                    q = {PEND_MAP[n]: p for n, p in zip(msg.get("name", []), msg.get("position", [])) if n in PEND_MAP}
                    if q:
                        self.send(q)
            except Exception as exc:  # keep relaying; the page shows the last error
                self.last_error = f"mirror: {exc}"

    def state(self) -> dict:
        m = self.measured()
        self._follow_choreography()
        self.pend.get()
        return {"main": self.main.client is not None, "pend": self.pend.client is not None, "armed": self.armed,
                "mirror": self.mirror, "fsm": self.fsm_name, "limits": self.arm.limits, "last_error": self.last_error,
                "command": self.command, "measured": m,
                "points_command": self.arm.points(self.command), "points_measured": self.arm.points(m) if m else None}

    def set_armed(self, on: bool) -> dict:
        self.armed = bool(on)
        m = self.measured() if self.armed else None
        if m:  # start from where the arm is, so the first command cannot jump to zeros
            self.command.update(self.arm.clamp(m))
        if not self.armed:
            self.mirror = False
            self.stop_fsm()
        return self.state()

    def fsm_files(self) -> dict[str, str]:
        found = {}
        for folder in (os.path.join(HOME, "Forward-Kinematics", "fsm"), os.path.join(ROOT, "rx200_driver", "fsm")):
            if os.path.isdir(folder):
                for f in sorted(os.listdir(folder)):
                    if f.startswith("rx200_") and f.endswith(".json"):
                        found.setdefault(f[:-5], os.path.join(folder, f))
        return found

    def start_fsm(self, name: str) -> dict:
        if not self.armed:
            raise RosbridgeError("turn Armed on first")
        path = self.fsm_files().get(name)
        if not path:
            raise RosbridgeError(f"no choreography {name!r}")
        doc = json.load(open(path, encoding="utf-8"))
        for service, args in (("/param_server/set_param", {"name": "robot_description", "value": self.arm.text}),
                              ("/fsm/update_logic", {"initial_state": doc["initial_state"], "states": doc["states"]}),
                              ("/fsm/set_running", {"running": True})):
            reply = self.main.call(service, args)
            if not reply.get("result"):
                raise RosbridgeError(f"{service}: {reply.get('status')}")
        self.fsm_name = name
        return self.state()

    def stop_fsm(self) -> None:
        self.fsm_name = None
        try:
            self.main.call("/fsm/set_running", {"running": False}, 3.0)
        except Exception:
            pass

    def hold(self) -> dict:
        """Stop what the panel is doing and ask the arm to stay where it measurably is. Not an emergency stop."""
        self.mirror = False
        self.stop_fsm()
        m = self.measured()
        return self.send(m) if m else self.state()

    def reach(self, target: list[float]) -> dict:
        start = self.measured() or self.command
        self.main.call("/param_server/set_param", {"name": "robot_description", "value": self.arm.text})
        reply = self.main.call("/ik/solve_robot", {
            "joint_state": {"name": ARM, "position": [start.get(n, 0.0) for n in ARM]}, "endeffector_frame": EE,
            "endeffector_pose": {"position": dict(zip("xyz", target)), "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}},
            "ik_position_only": True, "method": "JacobianPseudoinverse", "step_length": 0.5, "damping": 0.05,
            "position_tolerance": 0.005, "max_iterations": 500})
        v = reply.get("values", {})
        sol = v.get("configuration_solution")
        if not sol:
            raise RosbridgeError(reply.get("status") or "no IK solution")
        q = dict(zip(sol["name"], sol["position"]))
        converged, err = bool(v.get("converged")), (v.get("final_error") or {}).get("position")
        if not converged:  # the closest pose to an unreachable target can be a strange one: show nothing, send nothing
            return {**self.state(), "converged": False, "error_m": err, "sent": False, "closest": q}
        return {**self.send(q), "converged": True, "error_m": err}


panel: Panel | None = None


def request_allowed(headers, port: int) -> bool:
    """CSRF guard: a web page cannot send JSON cross-origin without a preflight, nor fake the Host (DNS rebinding)."""
    ctype = (headers.get("Content-Type") or "").split(";")[0].strip().lower()
    return ctype == "application/json" and headers.get("Host") in (f"127.0.0.1:{port}", f"localhost:{port}")


class Handler(BaseHTTPRequestHandler):
    def reply(self, body, ctype="application/json", code=200):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/api/state":
            return self.reply({**panel.state(), "choreographies": sorted(panel.fsm_files())})
        self.reply(open(os.path.join(HERE, "index.html"), "rb").read(), "text/html")

    def do_POST(self):
        if not request_allowed(self.headers, PORT):
            return self.reply({"error": "forbidden: need Content-Type application/json and a local Host"}, code=403)
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("body must be a JSON object")
            if self.path == "/api/armed":
                out = panel.set_armed(body.get("armed"))
            elif self.path == "/api/pose":
                out = panel.send({k: v for k, v in body.items() if k in ARM})
            elif self.path == "/api/hold":
                out = panel.hold()
            elif self.path == "/api/fsm/start":
                out = panel.start_fsm(str(body.get("name")))
            elif self.path == "/api/fsm/stop":
                panel.stop_fsm()
                out = panel.state()
            elif self.path == "/api/reach":
                out = panel.reach([float(body[k]) for k in "xyz"])
            elif self.path == "/api/mirror":
                if body.get("on") and not panel.armed:
                    raise RosbridgeError("turn Armed on first")
                panel.mirror = bool(body.get("on"))
                out = panel.state()
            else:
                return self.reply({"error": "not found"}, code=404)
            panel.last_error = ""
            self.reply(out)
        except (RosbridgeError, KeyError, ValueError, TypeError) as exc:
            panel.last_error = str(exc)
            self.reply({"error": str(exc)})

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    panel = Panel()
    print(f"RX200 panel on http://127.0.0.1:{PORT}  (runtime gateway :9095, Pendularm :{panel.pend.port}); Armed starts OFF")
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
