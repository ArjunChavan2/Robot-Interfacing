"""Panel tests: no hardware, no runtime needed (the FK cross-check needs ../Forward-Kinematics)."""
import os
import random
import sys
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import server  # noqa: E402

FK_REPO = os.path.join(HERE, "..", "..", "..", "Forward-Kinematics")


class ArmTest(unittest.TestCase):
    def setUp(self):
        self.arm = server.Arm()

    def test_home_pose_is_the_rx200_home(self):
        x, y, z = self.arm.points({})[-1]
        self.assertTrue(abs(x - 0.409) < 0.002 and abs(y) < 1e-9 and abs(z - 0.305) < 0.002, (x, y, z))

    def test_clamp_stays_inside_limits(self):
        q = self.arm.clamp({"shoulder": 9.0, "elbow": -9.0, "waist": 0.0})
        lo, hi = self.arm.limits["shoulder"]
        self.assertEqual(q["shoulder"], hi - server.MARGIN)
        self.assertEqual(q["elbow"], self.arm.limits["elbow"][0] + server.MARGIN)
        self.assertEqual(q["waist"], 0.0)

    @unittest.skipUnless(os.path.isdir(FK_REPO), "Forward-Kinematics repo not next to Robot-Interfacing")
    def test_matches_project_3_fk(self):
        sys.path.insert(0, os.path.join(FK_REPO, "src"))
        import fk, transform, urdf  # noqa: E402
        model = urdf.parse_urdf(self.arm.text)
        rng = random.Random(1)
        for _ in range(20):
            q = {n: rng.uniform(*self.arm.limits[n]) for n in server.ARM}
            world = fk.link_transforms(model.root_link, fk.joint_edges(model, q), fk.identity_pose())
            expect = transform.transform_translation(world[server.EE])
            got = self.arm.points(q)[-1]
            self.assertTrue(all(abs(a - b) < 1e-9 for a, b in zip(expect, got)), (expect, got))


class MeasuredTest(unittest.TestCase):
    def test_malformed_joint_states_are_ignored(self):
        class Fake:
            connected = True

            def latest(self, topic):
                return {"name": ["waist", "shoulder", "elbow"], "position": ["waist", float("nan"), 0.5]}

            def message_count(self, topic):
                return 1

        panel = make_panel()
        panel.main = type("G", (), {"get": lambda self: Fake()})()
        self.assertEqual(server.Panel.measured(panel), {"elbow": 0.5})


class FakeClient:
    connected = True

    def __init__(self, positions=None):
        self.positions, self.count = positions, 1

    def message_count(self, topic):
        return self.count

    def latest(self, topic):
        p = self.positions
        return {"name": list(p), "position": list(p.values())} if p else None


class FakeGateway:
    def __init__(self, positions=None):
        self.client, self.published = FakeClient(positions), []

    def get(self):
        return self.client

    def publish(self, topic, msg_type, msg):
        self.published.append(msg)
        return True


def make_panel(measured=None):
    p = server.Panel.__new__(server.Panel)
    p.arm, p.main, p.armed = server.Arm(), FakeGateway(measured), False
    p.seen_count, p.seen_at = None, 0.0
    p.command, p.mirror, p.fsm_name, p.last_error = {n: 0.0 for n in server.ARM}, False, None, ""
    return p


class SendTest(unittest.TestCase):
    def test_disarmed_publishes_nothing_but_updates_command(self):
        p = make_panel()
        out = p.send({"shoulder": 0.3})
        self.assertEqual(p.main.published, [])
        self.assertFalse(out["sent"])
        self.assertEqual(p.command["shoulder"], 0.3)

    def test_armed_publishes_one_clamped_trajectory(self):
        p = make_panel()
        p.armed = True
        p.send({"shoulder": 99.0, "elbow": -99.0, "waist": 99.0})
        self.assertEqual(len(p.main.published), 1)
        msg = p.main.published[0]
        self.assertEqual(msg["joint_names"], server.ARM)
        for n, v in zip(server.ARM, msg["points"][0]["positions"]):
            lo, hi = p.arm.limits[n]
            self.assertTrue(lo < v < hi, (n, v))

    def test_unnamed_joints_come_from_measured_pose(self):
        p = make_panel({"waist": 0.4, "wrist_angle": -0.2})
        p.armed = True
        p.send({"shoulder": 0.3})
        pos = dict(zip(server.ARM, p.main.published[0]["points"][0]["positions"]))
        self.assertEqual((pos["waist"], pos["wrist_angle"], pos["shoulder"], pos["elbow"]), (0.4, -0.2, 0.3, 0.0))

    def test_arming_seeds_command_from_measured(self):
        p = make_panel({"waist": 0.4})
        p.stop_fsm = lambda: None
        p.state = lambda: {}
        p.set_armed(True)
        self.assertEqual(p.command["waist"], 0.4)


class RequestAllowedTest(unittest.TestCase):
    def test_check(self):
        ok = {"Content-Type": "application/json", "Host": "127.0.0.1:8810"}
        self.assertTrue(server.request_allowed(ok, 8810))
        self.assertTrue(server.request_allowed({**ok, "Host": "localhost:8810", "Content-Type": "application/json; charset=utf-8"}, 8810))
        self.assertFalse(server.request_allowed({**ok, "Content-Type": "text/plain"}, 8810))
        self.assertFalse(server.request_allowed({**ok, "Host": "evil.example:8810"}, 8810))
        self.assertFalse(server.request_allowed({"Host": "127.0.0.1:8810"}, 8810))


class StaleTest(unittest.TestCase):
    def test_no_new_message_for_2s_means_no_measured_pose(self):
        p = make_panel({"waist": 0.4})
        with mock.patch.object(server.time, "monotonic", return_value=100.0):
            self.assertEqual(p.measured(), {"waist": 0.4})
        with mock.patch.object(server.time, "monotonic", return_value=101.9):
            self.assertEqual(p.measured(), {"waist": 0.4})
        with mock.patch.object(server.time, "monotonic", return_value=102.5):
            self.assertIsNone(p.measured())
            p.main.client.count += 1  # a new message makes it live again
            self.assertEqual(p.measured(), {"waist": 0.4})


if __name__ == "__main__":
    unittest.main()


class QuinticSampleTest(unittest.TestCase):
    W = [{"t": 0.0, "q": {"a": 0.0}, "v": {"a": 0.0}}, {"t": 1.0, "q": {"a": 1.0}, "v": {"a": 0.5}}, {"t": 3.0, "q": {"a": 0.0}, "v": {"a": 0.0}}]

    def test_hits_every_knot_and_clamps_outside(self):
        for w in self.W:
            self.assertAlmostEqual(server.quintic_sample(self.W, w["t"])["a"], w["q"]["a"], places=9)
        self.assertAlmostEqual(server.quintic_sample(self.W, -5)["a"], 0.0)
        self.assertAlmostEqual(server.quintic_sample(self.W, 99)["a"], 0.0)

    def test_velocity_is_continuous_through_a_knot(self):
        e = 1e-5
        before = (server.quintic_sample(self.W, 1 - e)["a"] - server.quintic_sample(self.W, 1 - 2 * e)["a"]) / e
        after = (server.quintic_sample(self.W, 1 + 2 * e)["a"] - server.quintic_sample(self.W, 1 + e)["a"]) / e
        self.assertAlmostEqual(before, 0.5, places=3)
        self.assertAlmostEqual(after, 0.5, places=3)
