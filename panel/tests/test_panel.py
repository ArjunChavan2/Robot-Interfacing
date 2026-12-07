"""Panel tests: no hardware, no runtime needed (the FK cross-check needs ../Forward-Kinematics)."""
import os
import random
import sys
import unittest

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


if __name__ == "__main__":
    unittest.main()


class MeasuredTest(unittest.TestCase):
    def test_malformed_joint_states_are_ignored(self):
        class Fake:
            connected = True

            def latest(self, topic):
                return {"name": ["waist", "shoulder", "elbow"], "position": ["waist", float("nan"), 0.5]}

        panel = server.Panel.__new__(server.Panel)
        panel.main = type("G", (), {"get": lambda self: Fake()})()
        self.assertEqual(server.Panel.measured(panel), {"elbow": 0.5})
