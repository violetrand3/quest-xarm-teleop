"""The NERO's simulated arms through every safety rule (scripts/nero_sim_check.py). Needs MuJoCo and mink (the
.venv-nero environment) and RoboCore's compiled cell of the lab: NERO_CELL=<robocore>/build/cell/<hash>. Skipped
without them."""

from __future__ import annotations

import os
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

CELL = os.environ.get("NERO_CELL", "")
try:
    import mink  # noqa: F401
    import mujoco  # noqa: F401
except ImportError:
    mujoco = None


@unittest.skipUnless(mujoco is not None and CELL and (Path(CELL) / "scene.xml").is_file(),
                     "needs MuJoCo, mink and NERO_CELL (RoboCore's compiled cell of the lab)")
class NeroSimRules(unittest.TestCase):
    def test_every_rule_at_the_real_arms_levels(self):
        import nero_sim_check as check
        from nero_setup import ARMS, REAL_SPEEDS, limits_at
        from nero_sim import SimNeroPair

        for speed in REAL_SPEEDS:
            lim = limits_at(speed)
            pair = SimNeroPair(ARMS, lim, Path(CELL))
            for name, ok, why in check.scenarios(pair, lim):
                with self.subTest(speed=speed, rule=name):
                    self.assertTrue(ok, why)

    def test_ready_pose_is_clear_and_inside_the_box(self):
        from nero_setup import ARMS, READY, limits_at
        from nero_sim import SimNeroPair

        pair = SimNeroPair(ARMS, limits_at(7.5), Path(CELL))
        self.assertEqual(pair.clearance_problems({n: pair.joints(n) for n in pair.names}), {})
        for a in ARMS:
            (x, y, z), _ = pair.fk(a.name, READY)
            x0, x1, y0, y1, z0, z1 = a.box
            self.assertTrue(x0 <= x <= x1 and y0 <= y <= y1 and z0 <= z <= z1, (a.name, x, y, z))


if __name__ == "__main__":
    unittest.main()
