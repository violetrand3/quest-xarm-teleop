#!/usr/bin/env python3
"""Saved routes (arm_routes.py): the path is simplified within its tolerance, walked without cutting corners at the
speed limits, under the control's rules (clearance, lead, faults), and driven from each hand's thumbstick: record at
home, save, go, come back, stop by a click or the side grip. Runs anywhere (the arms are test_yam_control's stand-in)."""

from __future__ import annotations

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "tests"))

import arm_routes as ar  # noqa: E402
from teleop_input import InputSample, InputView  # noqa: E402
from test_yam_control import FakePair  # noqa: E402
from yam_control import BimanualControl  # noqa: E402
from yam_setup import ARMS, Limits  # noqa: E402
from yam_teleop import YamTeleop  # noqa: E402

LIM = Limits()
UP = (0.0, 0.0, 0.0, 1.0)
IDENT = ("run", 1, "build", "sid", 1, 0, 0)
HOME = {"left": [0.3, 0.3, 0.3, 0.0, 0.0, 0.0], "right": [0.3, -0.3, 0.3, 0.0, 0.0, 0.0]}


def on_path(q, pts, tol=1e-9):
    return min(ar._seg_dev(q, a, b) for a, b in zip(pts, pts[1:])) <= tol


class SimplifyTests(unittest.TestCase):
    def test_a_wobbly_line_becomes_its_ends_and_a_corner_stays(self):
        line = [[i * 0.01, 0.002 * math.sin(i), 0.0] for i in range(101)]  # wobbles 0.1 deg: within the tolerance
        self.assertEqual(ar.simplify(line), [0, 100])
        corner = [[i * 0.01, 0.0, 0.0] for i in range(51)] + [[0.5, i * 0.01, 0.0] for i in range(1, 51)]
        keep = ar.simplify(corner)
        self.assertEqual(keep, [0, 50, 100])

    def test_every_dropped_point_stays_within_the_tolerance(self):
        import random

        rnd = random.Random(3)
        pts, q = [], [0.0] * 7
        for _ in range(400):
            q = [v + rnd.uniform(-0.01, 0.012) for v in q]
            pts.append(list(q))
        keep = ar.simplify(pts)
        kept = [pts[i] for i in keep]
        self.assertLess(len(keep), len(pts) / 3)
        for p in pts:
            self.assertLessEqual(min(ar._seg_dev(p, a, b) for a, b in zip(kept, kept[1:])), ar.SIMPLIFY_TOL + 1e-9)


class WalkerTests(unittest.TestCase):
    PTS = [[0.0, 0.0], [0.5, 0.0], [0.5, 0.3], [0.2, 0.3]]

    def walk(self, w, q, steps=1000):
        seen = []
        for _ in range(steps):
            p = w.propose(q)
            w.commit(p)
            seen.append(p)
            q = p
            if w.done:
                break
        return seen

    def test_on_the_path_at_the_joint_speed_and_exactly_to_its_end(self):
        w = ar.PathWalker(self.PTS, 0.35, 0.02)
        seen = self.walk(w, [0.0, 0.0])
        self.assertTrue(w.done)
        self.assertEqual(seen[-1], self.PTS[-1])
        for a, b in zip([[0.0, 0.0]] + seen, seen):
            self.assertLessEqual(max(abs(x - y) for x, y in zip(a, b)), 0.35 * 0.02 + 1e-12)
            self.assertTrue(on_path(b, self.PTS))
        self.assertAlmostEqual(len(seen) * 0.02, (0.5 + 0.3 + 0.3) / 0.35, delta=0.05)

    def test_the_tool_speed_limit(self):
        fk = lambda q: ((q[0] * 2.0, q[1] * 2.0, 0.0), UP)  # the tool moves twice as far as the joints  # noqa: E731
        w = ar.PathWalker(self.PTS, 0.35, 0.02, fk, 0.10)
        seen = self.walk(w, [0.0, 0.0], 3000)
        for a, b in zip([[0.0, 0.0]] + seen, seen):
            self.assertLessEqual(math.dist(fk(a)[0], fk(b)[0]), 0.10 * 0.02 + 1e-9)
        self.assertTrue(w.done)

    def test_a_step_not_made_is_proposed_again(self):
        w = ar.PathWalker(self.PTS, 0.35, 0.02)
        p1 = w.propose([0.0, 0.0])
        w.commit([0.0, 0.0])  # the control held it
        self.assertEqual(w.propose([0.0, 0.0]), p1)
        self.assertEqual(w.progress(), 1.0 - 1.0 if w.pos is None else w.progress())


def control(problems=None):
    pair = FakePair(problems=problems)
    return BimanualControl(pair, ARMS, LIM), pair


class AutoControlTests(unittest.TestCase):
    def test_the_arm_walks_the_path_its_gripper_stays_and_the_other_arm_is_untouched(self):
        c, pair = control()
        pts = [HOME["left"], [0.4, 0.3, 0.3, 0, 0, 0], [0.4, 0.4, 0.2, 0, 0, 0]]
        c.q["left"][6] = 0.4
        c.start_auto("left", ar.PathWalker(pts, 0.35, LIM.dt), "to here")
        for _ in range(200):
            r = c.tick({})
            if c.auto["left"] is None:
                break
            self.assertEqual(r["left"].state, "auto")
            self.assertTrue(on_path(c.q["left"][:6], pts, 1e-9))
            self.assertEqual(c.q["left"][6], 0.4)
        self.assertIsNone(c.auto["left"])
        self.assertEqual(c.auto_said["left"], "")
        self.assertEqual(c.q["left"][:6], pts[-1])
        self.assertEqual(c.q["right"][:6], HOME["right"])

    def test_held_by_the_clearance_rule_it_waits_and_after_a_while_stops(self):
        blocked = [False]
        c, pair = control(lambda q: {"left arm and table": 0.001} if blocked[0] and q["left"][0] > 0.35 else {})
        pts = [HOME["left"], [0.5, 0.3, 0.3, 0, 0, 0]]
        c.start_auto("left", ar.PathWalker(pts, 0.35, LIM.dt), "to here", stuck_s=1.0)
        blocked[0] = True
        for _ in range(200):
            r = c.tick({})
            if c.auto["left"] is None:
                break
        self.assertLessEqual(c.q["left"][0], 0.35 + 1e-9)
        self.assertTrue(c.auto_said["left"].startswith("stopped: held 1 s"), c.auto_said["left"])
        self.assertIn("too close", c.auto_said["left"])

    def test_a_step_ahead_of_the_measured_arm_waits_whole(self):
        import dataclasses

        lim = dataclasses.replace(LIM, joint_lead=0.05)
        pair = FakePair()
        c = BimanualControl(pair, ARMS, lim)
        pair.offset["left"] = [-0.049, 0, 0, 0, 0, 0, 0]  # the arm trails its command by 0.049 on joint 1
        pts = [HOME["left"], [0.5, 0.3, 0.3, 0, 0, 0]]
        c.start_auto("left", ar.PathWalker(pts, 0.35, lim.dt), "x")
        r = c.tick({})
        self.assertEqual(c.q["left"][:6], HOME["left"])  # 0.007 more would be 0.056 ahead: not made
        self.assertIn("waiting for the arm to catch up", r["left"].notes)
        pair.offset["left"] = [0.0] * 7
        c.tick({})
        self.assertGreater(c.q["left"][0], 0.3)

    def test_a_fault_or_the_grip_stops_it(self):
        c, pair = control()
        c.start_auto("left", ar.PathWalker([HOME["left"], [0.5, 0.3, 0.3, 0, 0, 0]], 0.35, LIM.dt), "x")
        c.tick({})
        said = c.engage("left")
        self.assertTrue(said[0].startswith("not engaged"))
        self.assertIsNone(c.auto["left"])
        self.assertEqual(c.auto_said["left"], "stopped by the side grip")
        c.start_auto("left", ar.PathWalker([c.q["left"][:6], [0.5, 0.3, 0.3, 0, 0, 0]], 0.35, LIM.dt), "x")
        c.fault = "right arm joint 2 is 0.30 rad from its command: ..."
        c.tick({})
        self.assertIsNone(c.auto["left"])
        self.assertTrue(c.auto_said["left"].startswith("stopped: right arm joint 2"))


class Hand:
    def __init__(self, p=(0.0, 1.0, -0.3)):
        self.p, self.q, self.grip, self.trigger, self.stick_x, self.click, self.seq = p, UP, 0.0, 0.0, 0.0, False, 0

    def view(self, now):
        self.seq += 1
        s = InputSample(now, self.seq, now, IDENT, 1, True, (), self.p, self.q, self.grip, self.trigger,
                        stick_x=self.stick_x, stick_click=self.click)  # fmt: skip
        return InputView(True, True, False, 1, s, (), 0)


class Rig:
    def __init__(self, folder, spots=("rackA", "rackB")):
        self.pair = FakePair()
        self.c = BimanualControl(self.pair, ARMS, LIM)
        self.t = YamTeleop(self.c, 1.0, 0.0, 400)
        self.said = []
        self.desk = ar.RouteDesk(self.c, folder, spots, HOME, log=self.said.append, meta={"by": "test"})
        self.hands = {"left": Hand(), "right": Hand()}
        self.now = 0

    def step(self, n=1):
        for _ in range(n):
            self.now += 20_000_000
            views = {h: x.view(self.now) for h, x in self.hands.items()}
            self.desk.tick(views, self.now)
            r = self.t.tick(views, self.now)
            self.desk.after_step(r, self.now)
        return r

    def click(self, h="left"):
        self.hands[h].click = True
        self.step(3)
        self.hands[h].click = False
        self.step()

    def hold(self, h="left"):
        self.hands[h].click = True
        self.step(int(ar.HOLD_S / 0.02) + 3)
        self.hands[h].click = False
        self.step()

    def grip(self, h, on):
        self.hands[h].grip = 1.0 if on else 0.0
        self.step(2)

    def drive(self, h, dx, dy, dz, steps=150):
        """Teleop: press the grip and move the hand (world x = -LOCAL z, y = -LOCAL x, z = LOCAL y)."""
        hand = self.hands[h]
        self.grip(h, True)
        x0 = hand.p
        for i in range(1, steps + 1):
            f = i / steps
            hand.p = (x0[0] - dy * f, x0[1] + dz * f, x0[2] - dx * f)
            self.step()
        self.step(60)
        self.grip(h, False)


class DeskTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.folder = Path(self.tmp.name)
        self.r = Rig(self.folder)
        self.r.step(3)

    def tearDown(self):
        self.tmp.cleanup()

    def record_rackA(self):
        r = self.r
        r.hold("left")
        self.assertIsNotNone(r.desk.rec["left"], r.said)
        r.drive("left", 0.10, 0.05, -0.08)
        r.hold("left")
        self.assertIsNone(r.desk.rec["left"])
        return json.loads((self.folder / "left_rackA.json").read_text())

    def test_record_save_back_and_go(self):
        r = self.r
        d = self.record_rackA()
        end = list(r.c.q["left"][:6])
        self.assertEqual(d["format"], ar.ROUTE_FORMAT)
        self.assertEqual((d["spot"], d["arm"], d["by"]), ("rackA", "left", "test"))
        self.assertEqual(d["points"][0]["q"], HOME["left"])
        self.assertLess(max(abs(a - b) for a, b in zip(d["points"][-1]["q"], end)), 1e-5)
        self.assertIn("xyz_m", d["points"][-1]["tool"])
        self.assertLessEqual(len(d["points"]), 10)  # a straight drive: a few points
        self.assertIn("left arm: at rackA (click: back home)", r.desk.status(r.now))
        # back home along the route
        r.click("left")
        self.assertEqual(r.desk.moving["left"], "back from rackA")
        for _ in range(600):
            r.step()
            if not r.desk.moving["left"]:
                break
        self.assertEqual(r.c.q["left"][:6], HOME["left"])
        self.assertTrue(r.desk.at_home("left"))
        self.assertIn("left arm: >rackA (click: go)", r.desk.status(r.now))
        # and there again
        r.click("left")
        self.assertEqual(r.desk.moving["left"], "to rackA")
        rep = r.step()
        self.assertEqual(rep["left"].arm, "auto")
        for _ in range(600):
            r.step()
            if not r.desk.moving["left"]:
                break
        self.assertLess(max(abs(a - b) for a, b in zip(r.c.q["left"][:6], d["points"][-1]["q"])), 1e-9)
        self.assertEqual(r.c.q["right"][:6], HOME["right"])  # the other arm never moved

    def test_a_click_or_the_grip_stops_a_move(self):
        r = self.r
        self.record_rackA()
        r.click("left")
        r.step(5)
        r.click("left")
        self.assertEqual(r.desk.moving["left"], "")
        self.assertIsNone(r.c.auto["left"])
        here = list(r.c.q["left"])
        r.step(20)
        self.assertEqual(r.c.q["left"], here)  # it holds
        r.click("left")  # near rackA's end: back
        self.assertTrue(r.desk.moving["left"].startswith("back from"))
        r.step(5)
        r.hands["left"].grip = 1.0
        r.step(3)
        self.assertEqual(r.desk.moving["left"], "")
        self.assertTrue(r.c.engaged["left"], r.said)  # the press took the arm

    def test_refusals(self):
        r = self.r
        r.click("left")  # at home, no route yet
        self.assertIn("no route to rackA", r.said[-1])
        r.drive("left", 0.2, 0.0, 0.0)
        r.hold("left")  # recording starts at home only
        self.assertIn("a route starts at home", r.said[-1])
        r.drive("left", 0.3, 0.0, 0.0)  # 50 cm away: neither near home nor near a spot
        r.click("left")
        self.assertIn("not at home or near a saved spot", r.said[-1])
        self.assertEqual(r.desk.moving["left"], "")

    def test_flicks_choose_the_spot_and_resaving_keeps_the_old_one(self):
        r = self.r
        self.assertEqual(r.desk.chosen("left"), "rackA")
        r.hands["left"].stick_x = 0.9
        r.step(3)
        r.hands["left"].stick_x = 0.9
        r.step(3)  # held over: one step only
        self.assertEqual(r.desk.chosen("left"), "rackB")
        r.hands["left"].stick_x = 0.0
        r.step()
        r.hands["left"].stick_x = -0.9
        r.step()
        self.assertEqual(r.desk.chosen("left"), "rackA")
        r.hands["left"].stick_x = 0.0
        self.record_rackA()
        r.click("left")
        for _ in range(600):
            r.step()
            if not r.desk.moving["left"]:
                break
        self.record_rackA()
        self.assertTrue((self.folder / "left_rackA.prev.json").is_file())
        routes, bad = ar.load_routes(self.folder, "left", 6, home=HOME["left"])
        self.assertEqual((list(routes), bad), (["rackA"], []))

    def test_files_that_do_not_fit_are_left_out_and_said(self):
        good = ar.Route("rackA", "left", [HOME["left"], [0.4, 0.3, 0.3, 0, 0, 0]])
        ar.save_route(self.folder, good)
        (self.folder / "left_far.json").write_text(json.dumps({**good.to_json(), "spot": "far", "points": [{"q": [0.6] * 6}, {"q": [0.4] * 6}]}))
        (self.folder / "left_wrong.json").write_text(json.dumps({**good.to_json(), "spot": "other"}))
        (self.folder / "left_bad.json").write_text("{")
        routes, bad = ar.load_routes(self.folder, "left", 6, home=HOME["left"])
        self.assertEqual(list(routes), ["rackA"])
        self.assertEqual(len(bad), 3, bad)
        self.assertTrue(any("does not start at home" in b for b in bad))

    def test_the_session_end_brings_an_arm_at_a_spot_home_along_its_route(self):
        r = self.r
        self.record_rackA()
        r.desk.end(r.now)
        self.assertEqual(r.desk.return_home(r.now), ["left"])
        for _ in range(600):
            r.c.tick({})
            if r.c.auto["left"] is None:
                break
        self.assertEqual(r.c.q["left"][:6], HOME["left"])


if __name__ == "__main__":
    unittest.main()
