"""The joint lead limit (yam_setup.Limits.joint_lead, the NERO's 0.12 rad) on simulated arms that follow their
commands like the real NERO joints do (fitted on the 2026-12-07 speed-15 session: about 2 rad/s^2 and 0.16 s; 0.35 deg
rms over 50 s): no joint is ever commanded further than the lead ahead of where it is, so the lab helper's watchdog
(14.3 deg) is not reached; the arm still gets where the hand goes. On arms that follow at once it changes nothing.
Needs MuJoCo, mink and NERO_CELL (RoboCore's compiled cell of the lab); skipped without them."""

from __future__ import annotations

import math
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


def laggy(base, accel=2.0):
    class Laggy(base):
        """The commands reach the joints through a 2 rad/s^2, 0.16 s follower (the real NERO's, measured)."""
        A, T, DT = accel, 0.16, 0.02

        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.meas = {n: list(self.state[n]) for n in self.names}
            self.vel = {n: [0.0] * 7 for n in self.names}

        def place(self, name, q):
            super().place(name, q)
            self.meas[name], self.vel[name] = list(q), [0.0] * 7

        def advance(self):
            for n in self.names:
                for i in range(7):
                    vd = min(max((self.state[n][i] - self.meas[n][i]) / self.T, -1.5), 1.5)
                    v = min(max(vd, self.vel[n][i] - self.A * self.DT), self.vel[n][i] + self.A * self.DT)
                    self.vel[n][i] = v
                    self.meas[n][i] += v * self.DT
                self.meas[n][7] = self.state[n][7]

        def joints(self, name):
            return list(self.meas[name])

    return Laggy


@unittest.skipUnless(mujoco is not None and CELL, "needs MuJoCo, mink and NERO_CELL (RoboCore's compiled cell of the lab)")
class JointLead(unittest.TestCase):
    def run_hand(self, pair_cls, lim, notes=None):
        from nero_setup import ARMS, READY
        from yam_control import BimanualControl, Request

        pair = pair_cls(ARMS, lim, Path(CELL))
        for n in pair.names:
            pair.place(n, list(READY) + [1.0])
        c = BimanualControl(pair, ARMS, lim)
        for n in pair.names:
            c.engage(n)
        p0, q0 = pair.fk("left", READY)
        gaps, cmds = [], []
        for k in range(250):  # the hand: 12 cm toward the middle and back, twice, briskly (faster than the arm may go)
            y = 0.12 * math.sin(k * 0.02 * 2 * math.pi / 1.2) ** 2
            goal = ((p0[0], p0[1] - y, p0[2]), q0)
            r = c.tick({"left": Request(goal), "right": Request(pair.fk("right", READY))})
            self.assertEqual(c.fault, "")
            if notes is not None:
                notes.extend(x for x in r["left"].notes if "catch up" in x)
            cmds.append(list(c.q["left"][:7]))
            gaps.append(max(abs(a - b) for a, b in zip(c.q["left"][:7], pair.joints("left")[:7])))
            if hasattr(pair, "advance"):
                pair.advance()
        for _ in range(150):  # the hand still: the arm settles where it is
            c.tick({"left": Request(goal), "right": Request(pair.fk("right", READY))})
            if hasattr(pair, "advance"):
                pair.advance()
        end = pair.fk("left", pair.joints("left")[:7])[0]
        return max(gaps), cmds, math.dist(end, goal[0])

    def test_the_real_nero_joints_follow_a_brisk_hand_without_a_stop(self):
        from nero_setup import JOINT_LEAD, limits_at
        from nero_sim import SimNeroPair

        gap, _, off = self.run_hand(laggy(SimNeroPair), limits_at(15))
        self.assertLessEqual(gap, JOINT_LEAD + 1e-9)
        self.assertLess(off, 0.005)

    def test_a_joint_slower_than_its_commands_is_waited_for_and_the_arm_still_gets_there(self):
        # a sluggish arm (0.15 rad/s^2): without the lead its commands run further ahead; with it, never more than the lead
        # (the case that stopped the real right arm, joints reversing at full speed near the edge of its reach, is checked
        # on the recorded commands in nero_setup.JOINT_LEAD's note: 17.8 deg behind without the lead, 7.5 with it)
        import dataclasses

        from nero_setup import JOINT_LEAD, limits_at
        from nero_sim import SimNeroPair

        free, _, _ = self.run_hand(laggy(SimNeroPair, accel=0.15), dataclasses.replace(limits_at(15), joint_lead=0.0))
        self.assertGreater(free, JOINT_LEAD)
        said = []
        gap, _, off = self.run_hand(laggy(SimNeroPair, accel=0.15), limits_at(15), notes=said)
        self.assertLessEqual(gap, JOINT_LEAD + 1e-9)
        self.assertTrue(said and said[0].startswith("waiting for joint"), said[:3])
        self.assertLess(off, 0.005)

    def test_on_arms_that_follow_at_once_it_changes_nothing(self):
        import dataclasses

        from nero_setup import limits_at
        from nero_sim import SimNeroPair

        _, with_lead, _ = self.run_hand(SimNeroPair, limits_at(15))
        _, without, _ = self.run_hand(SimNeroPair, dataclasses.replace(limits_at(15), joint_lead=0.0))
        self.assertEqual(with_lead, without)


if __name__ == "__main__":
    unittest.main()
