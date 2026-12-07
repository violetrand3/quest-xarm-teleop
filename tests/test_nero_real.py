"""The real-arm layer (nero_real.py) against the lab's own arm helper running with its STAND-IN arms (RoboCore's
python/dev/nero_side.py serve --fake): no hardware. Needs the .venv-nero environment, NERO_CELL (RoboCore's compiled
cell of the lab) and NERO_HELPER (the path of RoboCore's python/dev/nero_side.py). Skipped without them."""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
CELL, HELPER = os.environ.get("NERO_CELL", ""), os.environ.get("NERO_HELPER", "")
try:
    import mink  # noqa: F401
    import mujoco  # noqa: F401
except ImportError:
    mujoco = None


@unittest.skipUnless(mujoco is not None and CELL and HELPER and Path(HELPER).is_file(),
                     "needs MuJoCo, mink, NERO_CELL and NERO_HELPER (RoboCore's python/dev/nero_side.py)")
class RealNeroOnStandInArms(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="nh")  # a short path: a Unix socket's is limited to 107 characters
        self.sock = os.path.join(self.dir, "piper.sock")
        self.helper = subprocess.Popen([sys.executable, "-u", HELPER, "serve", "--fake", "--arm", "left=can_fake_l", "--arm",
                                        "right=can_fake_r", "--sock", self.sock], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)  # fmt: skip
        for _ in range(100):
            if os.path.exists(self.sock):
                break
            time.sleep(0.05)

    def tearDown(self):
        self.helper.terminate()
        self.helper.wait(timeout=10)

    def op(self, *args):
        subprocess.run([sys.executable, HELPER, *args, "--sock", self.sock], check=True, capture_output=True)

    def test_refuses_arms_that_are_off_then_follows_and_reports_the_helpers_stop(self):
        import nero_real
        from nero_setup import ARMS, limits_at
        from yam_control import BimanualControl, Request

        lim = limits_at(7.5)
        nero_real.other_clients = lambda: []  # the PC running the tests may run unrelated RoboCore stacks
        with self.assertRaisesRegex(nero_real.HelperError, "switched on"):
            nero_real.RealNeroPair(ARMS, lim, Path(CELL), self.sock, log=lambda m: None)
        for arm in ("left", "right"):
            self.op("on", "--role", arm)
            self.op("goto", "--role", arm, "--named", "ready")
        time.sleep(8)  # the helper walks to ready at 0.35 rad/s
        pair = nero_real.RealNeroPair(ARMS, lim, Path(CELL), self.sock, log=lambda m: None)
        try:
            c = BimanualControl(pair, ARMS, lim)
            for n in pair.names:
                self.assertEqual(c.engage(n), [])
            start = {n: pair.fk(n, c.q[n][:7]) for n in pair.names}
            goal = ((start["left"][0][0] + 0.04, start["left"][0][1], start["left"][0][2]), start["left"][1])
            for _ in range(200):
                c.tick({"left": Request(goal, grip=0.3), "right": Request(start["right"])})
                self.assertEqual(c.fault, "")
                time.sleep(0.02)
            meas = pair.joints("left")
            self.assertLess(abs(pair.fk("left", meas[:7])[0][0] - goal[0][0]), 0.003)  # the measured arm got there
            self.assertAlmostEqual(meas[7], 0.3, delta=0.02)
            self.assertEqual(pair.helper_faults(), {})
            self.op("estop", "--role", "right")
            self.assertIn("right", pair.helper_faults())
        finally:
            pair.close()

    def test_park_all_folds_both_arms_into_rest_and_switches_them_off(self):
        # the session's end on the real NERO (yam_live.py --nero-end park): from ready, the helper's own park
        import nero_real
        from nero_setup import ARMS, limits_at

        nero_real.other_clients = lambda: []
        for arm in ("left", "right"):
            self.op("on", "--role", arm)
            self.op("goto", "--role", arm, "--named", "ready")
        time.sleep(8)
        pair = nero_real.RealNeroPair(ARMS, limits_at(7.5), Path(CELL), self.sock, log=lambda m: None)
        try:
            self.assertEqual(pair.park_all(), "")
            prog = pair.park_progress()
            self.assertTrue(all(v.startswith("folding into rest") for v in prog.values()), prog)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 60 and not all(v == "parked, motors off" for v in prog.values()):
                time.sleep(0.5)
                prog = pair.park_progress()
            self.assertEqual(prog, {"left": "parked, motors off", "right": "parked, motors off"})
            self.assertEqual({n: a["phase"] for n, a in pair._read(fresh=True).items()}, {"left": "ready", "right": "ready"})
        finally:
            pair.close()


if __name__ == "__main__":
    unittest.main()
