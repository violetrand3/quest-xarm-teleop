"""nero_real.bring_up (scripts/teleop nero-try/nero-record's start) against a stand-in for the lab's arm helper whose
arm, like the real left NERO on 2026-12-07, follows nothing for the first 0.8 s of the walk and then responds like the
real joints (about 2 rad/s^2, 0.16 s), with the helper's own rules: its command walks to the goal at its cap (0.7
rad/s) and an arm more than 0.25 rad behind its command is stopped (a fault). Needs the .venv-nero environment."""

from __future__ import annotations

import math
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
try:
    import nero_real
    from nero_setup import READY
except ImportError:  # MuJoCo / mink missing
    nero_real = None


class StandInHelper:
    VMAX, TRACK, A, T = 0.7, 0.25, 2.0, 0.16

    def __init__(self, start: dict, deaf_s: float = 0.8):
        self.q = {n: list(q) for n, q in start.items()}
        self.v = {n: [0.0] * 7 for n in start}
        self.cmd = {n: list(q) for n, q in start.items()}
        self.goal = {n: None for n in start}
        self.phase = {n: "ready" for n in start}
        self.fault = {n: "" for n in start}
        self.deaf_until = {n: None for n in start}
        self.deaf_s, self.t = deaf_s, time.monotonic()

    def _advance(self):
        now = time.monotonic()
        while self.t + 0.01 <= now:
            self.t += 0.01
            for n in self.q:
                if self.phase[n] != "running":
                    continue
                if self.goal[n] is not None:
                    self.cmd[n] = [c + min(max(g - c, -self.VMAX * 0.01), self.VMAX * 0.01) for c, g in zip(self.cmd[n], self.goal[n])]
                if self.deaf_until[n] is None or self.t >= self.deaf_until[n]:
                    for i in range(7):
                        vd = min(max((self.cmd[n][i] - self.q[n][i]) / self.T, -1.5), 1.5)
                        self.v[n][i] = min(max(vd, self.v[n][i] - self.A * 0.01), self.v[n][i] + self.A * 0.01)
                        self.q[n][i] += self.v[n][i] * 0.01
                if max(abs(a - b) for a, b in zip(self.q[n], self.cmd[n])) > self.TRACK:
                    self.fault[n], self.phase[n] = "a joint is behind its command", "fault"

    def _st(self, n):
        return {"phase": self.phase[n], "fault": self.fault[n], "q": list(self.q[n])}

    def ask(self, r):
        self._advance()
        n, op = r.get("role"), r["op"]
        if op == "state":
            return {"arms": {m: self._st(m) for m in self.q}} if n is None else self._st(n)
        if op == "on":
            self.phase[n], self.cmd[n], self.goal[n] = "running", list(self.q[n]), None
            return {"ok": True}
        if op == "goto":
            if self.goal[n] is None and self.deaf_until[n] is None:
                self.deaf_until[n] = self.t + self.deaf_s  # deaf from the first goal on
            self.goal[n] = list(r["q"])
            return {"ok": True}
        if op == "hold":
            self.goal[n] = list(self.q[n])
            return {"ok": True}
        return {"error": op}

    def close(self):
        pass


@unittest.skipUnless(nero_real is not None, "needs the .venv-nero environment (MuJoCo, mink)")
class BringUp(unittest.TestCase):
    START = [v + math.radians(d) for v, d in zip(READY, (15, -15, 15, 15, -15, 15, 15))]

    def test_the_old_walk_runs_away_from_an_arm_that_does_not_follow_yet_and_is_stopped(self):
        h = StandInHelper({"left": self.START, "right": list(READY)})
        why = nero_real.bring_up(h, READY, log=lambda m: None, lead=10.0, settle_s=0.0)
        self.assertIn("stopped on its way", why)

    def test_the_walk_waits_for_the_arm_and_gets_there(self):
        h = StandInHelper({"left": self.START, "right": list(READY)})
        said = []
        self.assertEqual(nero_real.bring_up(h, READY, log=said.append, settle_s=0.0), "")
        self.assertEqual(h.phase, {"left": "running", "right": "running"})
        self.assertLess(max(abs(a - b) for a, b in zip(h.q["left"], READY)), nero_real.AT_READY)
        self.assertTrue(any("behind its goal" in m for m in said))

    def test_an_arm_that_never_follows_is_held_and_said_so(self):
        h = StandInHelper({"left": self.START, "right": list(READY)}, deaf_s=1e9)
        why = nero_real.bring_up(h, READY, log=lambda m: None, settle_s=0.0)
        self.assertIn("does not follow its commands", why)
        self.assertEqual(h.fault["left"], "")


if __name__ == "__main__":
    unittest.main()
