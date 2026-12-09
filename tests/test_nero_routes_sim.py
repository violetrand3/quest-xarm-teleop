"""Saved routes on the NERO's simulated arms (the lab's cell, real IK and clearance model): a route recorded with the
thumbstick and teleop is saved from ready, goes and comes back on its path without coming closer to anything than
allowed, and yam_live.py --go drives one arm there and back without a headset. Needs MuJoCo, mink (the .venv-nero
environment) and NERO_CELL=<robocore>/build/cell/<hash>; skipped without them."""

from __future__ import annotations

import contextlib
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "tests"))

CELL = os.environ.get("NERO_CELL", "")
try:
    import mink  # noqa: F401
    import mujoco  # noqa: F401
except ImportError:
    mujoco = None


@unittest.skipUnless(mujoco is not None and CELL and (Path(CELL) / "scene.xml").is_file(),
                     "needs MuJoCo, mink and NERO_CELL (RoboCore's compiled cell of the lab)")
class NeroRoutes(unittest.TestCase):
    def setUp(self):
        import arm_routes as ar
        from nero_setup import ARMS, READY, limits_at
        from nero_sim import SimNeroPair
        from test_arm_routes import Hand
        from yam_control import BimanualControl
        from yam_teleop import YamTeleop

        self.ar, self.READY = ar, READY
        self.tmp = tempfile.TemporaryDirectory()
        self.folder = Path(self.tmp.name)
        self.pair = SimNeroPair(ARMS, limits_at(7.5), Path(CELL))
        for n in self.pair.names:
            self.pair.place(n, list(READY) + [1.0])
        self.c = BimanualControl(self.pair, ARMS, limits_at(7.5))
        self.t = YamTeleop(self.c, 0.667, 0.0, 400)
        self.said = []
        self.desk = ar.RouteDesk(self.c, self.folder, ["rackA"], {n: READY for n in self.pair.names}, log=self.said.append)
        self.hands = {"left": Hand((-0.25, 1.0, -0.3)), "right": Hand((0.25, 1.0, -0.3))}
        self.now, self.clear = 0, []

    def tearDown(self):
        self.tmp.cleanup()

    def step(self, n=1):
        for _ in range(n):
            self.now += 20_000_000
            views = {h: x.view(self.now) for h, x in self.hands.items()}
            self.desk.tick(views, self.now)
            r = self.t.tick(views, self.now)
            self.desk.after_step(r, self.now)
            self.clear.append(self.pair.clearance_problems(self.c.q))

    def press(self, steps):
        self.hands["left"].click = True
        self.step(steps)
        self.hands["left"].click = False
        self.step()

    def test_record_then_go_and_come_back_on_the_path(self):
        ar, L = self.ar, self.hands["left"]
        self.step(3)
        self.press(80)  # hold: recording starts
        L.grip = 1.0
        self.step(2)
        for i in range(1, 301):  # forward 20 cm and down 12 cm of hand (2/3 of it at the arm)
            f = i / 300
            L.p = (-0.25, 1.0 - 0.12 * f, -0.3 - 0.20 * f)
            self.step()
        self.step(50)
        L.grip = 0.0
        self.step(2)
        self.press(80)  # hold: saved
        self.assertIn("rackA", self.desk.routes["left"], self.said)
        d = json.loads((self.folder / "left_rackA.json").read_text())
        self.assertEqual(d["points"][0]["q"], [round(v, 6) for v in self.READY])
        self.assertGreater(d["points"][-1]["tool"]["xyz_m"][0], d["points"][0]["tool"]["xyz_m"][0] + 0.08)  # toward the wall
        path = self.desk.routes["left"]["rackA"].path
        for come_back in (True, False):
            self.clear.clear()
            self.press(3)  # click: back home, then to rackA
            worst = 0.0
            for _ in range(1500):
                self.step()
                worst = max(worst, min(ar._seg_dev(self.c.q["left"][:7], a, b) for a, b in zip(path, path[1:])))
                if not self.desk.moving["left"]:
                    break
            self.assertEqual(self.c.auto_said["left"], "", self.said)
            self.assertLess(worst, 1e-6)  # on the saved path all the way
            self.assertEqual(self.clear[-1], {})
            self.assertTrue(self.desk.at_home("left") if come_back else self.desk.where("left") == "rackA")
        self.assertEqual(self.c.q["right"][:7], list(self.READY))  # the other arm never moved

    def test_yam_live_go_there_and_home_without_a_headset(self):
        import yam_live

        route = self.ar.Route("rackA", "left", [list(self.READY), [0.006, 0.902, -0.014, 1.010, -0.128, -0.373, 1.202]])
        self.ar.save_route(self.folder, route)
        for where, want in (("rackA", "there"), ("home", "already there"), ("rackB", "no route")):
            out = io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
                rc = yam_live.main(["--robot", "nero", "--cell", CELL, "--arms", "sim", "--routes-dir", str(self.folder),
                                    "--go", f"left:{where}", "--port", "28898", "--view-port", "28899"])
            res = json.loads(out.getvalue().strip().splitlines()[-1])
            self.assertTrue(res["go"]["result"].startswith(want), res)
            self.assertEqual(rc, 0 if want != "no route" else 3)
            self.assertTrue(res["holding"])



@unittest.skipUnless(mujoco is not None and CELL and (Path(CELL) / "scene.xml").is_file(),
                     "needs MuJoCo, mink and NERO_CELL (RoboCore's compiled cell of the lab)")
class FirstLink(unittest.TestCase):
    """The operator's PC connects some seconds after the lab program starts (its tunnel and sender start after it): on
    2026-12-09 that took more than the 10 s a lost link is allowed, and two sessions ended before they began."""

    def run_live(self, connect_at=None, hold_s=0.0):
        import socket
        import threading
        import time

        import yam_live

        def client():
            time.sleep(connect_at)
            c = socket.create_connection(("127.0.0.1", 28898))
            time.sleep(hold_s)
            c.close()

        if connect_at is not None:
            threading.Thread(target=client, daemon=True).start()
        out = io.StringIO()
        t0 = time.monotonic()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
            yam_live.main(["--robot", "nero", "--cell", CELL, "--arms", "sim", "--port", "28898", "--view-port", "28899",
                           "--link-lost-exit-s", "2", "--first-link-s", "4", "--duration", "12"])
        return json.loads(out.getvalue().strip().splitlines()[-1])["ended_by"], time.monotonic() - t0

    def test_the_first_connection_has_its_own_allowance(self):
        why, took = self.run_live()
        self.assertEqual(why, "the operator's PC did not connect within 4 s of the start")

    def test_a_late_first_connection_is_fine_and_a_loss_after_it_counts_as_before(self):
        why, took = self.run_live(connect_at=3.0, hold_s=3.0)  # later than the 2 s a lost link is allowed
        self.assertEqual(why, "no connection from the operator's PC for 2 s")


if __name__ == "__main__":
    unittest.main()
