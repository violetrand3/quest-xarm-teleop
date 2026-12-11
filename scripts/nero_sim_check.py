#!/usr/bin/env python3
"""Bimanual NERO, SIMULATION ONLY: the YAM's safety rules (yam_sim_check.py) on the NERO lab's two arms. Drives the
simulated arms (nero_sim, RoboCore's compiled cell of the lab) through scripted requests and checks that each rule
does what it should. No hardware is opened.

    .venv-nero/bin/python scripts/nero_sim_check.py --cell <robocore>/build/cell/<hash> [--speed 7.5]

Prints one line per scenario (PASS/FAIL and the numbers behind it) and exits 1 if any failed.
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import sys
import time
from pathlib import Path
from typing import Callable

from nero_setup import ARMS, LEFT, READY, SPEEDS, limits_at
from teleop_rotation import q_angle, q_from_rotvec, q_mul
from yam_control import BimanualControl, Request
from yam_limits import dist
from yam_setup import Limits

N = 7
OPEN = 1.0
STEP_MS: list = []


class Run:
    def __init__(self, pair, arms=ARMS, lim: Limits = Limits(), start=None):
        self.pair, self.lim = pair, lim
        for n in pair.names:
            q = list(READY)
            if callable(start):  # a tool pose per arm, reached with the IK from READY (set-up only)
                goal = start(n, pair.fk(n, READY))
                for _ in range(80):
                    q, e, er = pair.solve(n, goal, q)
                    if e < 1e-4 and er < 1e-3:
                        break
                assert e < 1e-3 and er < 1e-2, f"set-up pose out of reach ({e * 1000:.0f} mm, {math.degrees(er):.0f} deg)"
            pair.place(n, list(q) + [OPEN])
        self.c = BimanualControl(pair, arms, lim)
        for n in pair.names:
            self.c.engage(n)
        self.start = {n: pair.fk(n, self.c.q[n][:N]) for n in pair.names}
        self.reports, self.ms, self.problems = [], [], []

    def tool(self, n):
        return self.pair.fk(n, self.c.q[n][:N])

    def go(self, steps: int, request: Callable[[int], dict]) -> None:
        for k in range(steps):
            req = request(k)
            reqs = {n: req.get(n, Request(self.tool(n))) for n in self.pair.names}
            t = time.perf_counter()
            self.reports.append(self.c.tick(reqs))
            self.ms.append((time.perf_counter() - t) * 1000)
            STEP_MS.append(self.ms[-1])
            self.problems.append(self.pair.clearance_problems(self.c.q))

    def notes(self, n) -> set:
        return {x.split(":")[0].split(" (")[0] for r in self.reports for x in r[n].notes}

    def max_step(self, n) -> float:
        poses = [self.start[n]] + [self.pair.fk(n, r[n].q[:N]) for r in self.reports]
        return max(dist(a[0], b[0]) for a, b in zip(poses, poses[1:]))


def moved(pose, dx=0.0, dy=0.0, dz=0.0):
    return ((pose[0][0] + dx, pose[0][1] + dy, pose[0][2] + dz), pose[1])


def steps_for(lim: Limits, metres: float, extra: int = 60) -> int:
    return int(metres / (lim.tool_speed * lim.dt)) + extra


def scenarios(pair, lim: Limits) -> list[tuple[str, bool, str]]:
    out = []
    STEP_MS.clear()
    v = lim.tool_speed * lim.dt

    r = Run(pair, lim=lim)
    goal = moved(r.start["left"], dx=0.06)
    r.go(steps_for(lim, 0.06), lambda k: {"left": Request(goal)})
    e = dist(r.tool("left")[0], goal[0])
    out.append(("follows a 6 cm move", e < 0.002 and r.max_step("left") <= v + 1e-4,
                f"ends {e * 1000:.1f} mm from the target; fastest step {r.max_step('left') * 1000:.1f} mm (limit {v * 1000:.1f})"))

    # the box ceiling, lowered to 0.35 m: 5 cm over the ready pose (0.30 m since 2026-12-10; it was 0.25 over the
    # ready pose at 0.16)
    low_top = [dataclasses.replace(a, box=a.box[:5] + (0.35,)) for a in ARMS]
    r = Run(pair, arms=low_top, lim=lim)
    r.go(steps_for(lim, 0.2), lambda k: {"left": Request(moved(r.start["left"], dz=0.3))})
    z = r.tool("left")[0][2]
    out.append(("stops at the box ceiling", abs(z - 0.35) < 0.003 and "at the box edge" in r.notes("left"),
                f"grasp point at z {z * 1000:.0f} mm, box top 350 mm"))

    r = Run(pair, lim=lim)
    r.go(5, lambda k: {"left": Request(moved(r.start["left"], dx=0.004 * k + (0.12 if k == 4 else 0)))})
    st = r.reports[-1]["left"]
    out.append(("a 12 cm jump in one step lets the arm go", st.state == "let go" and not r.c.engaged["left"] and r.max_step("left") <= v + 1e-4,
                f"state {st.state}: {st.notes[0] if st.notes else ''}"))

    # both hands toward the middle, past each other
    r = Run(pair, lim=lim)
    r.go(steps_for(lim, 0.6), lambda k: {"left": Request(moved(r.start["left"], dy=-0.6)), "right": Request(moved(r.start["right"], dy=0.6))})
    cross = [w for p in r.problems for w in p if w.startswith("left") and "right" in w]
    gap = dist(r.tool("left")[0], r.tool("right")[0])
    out.append(("the two arms stop before touching", not cross and bool({"too close", "sliding past the other arm", "at the box edge"} & (r.notes("left") | r.notes("right"))),
                f"grasp points {gap * 1000:.0f} mm apart when stopped; no part closer than {lim.clearance * 1000:.0f} mm at any step"
                + (f"; problems: {cross[:2]}" if cross else "")))

    # (The YAM's "slides past the other arm" scenario is left out: with the gripper pointing down each NERO reaches
    # only about 0.45 m sideways, so the two grasp points barely meet in the middle; the sliding is the same code,
    # checked on the YAM.)

    # the desk: the box floor below the desk, the hand goes 45 cm down (the ready pose is 0.30 m over the desk)
    low = [dataclasses.replace(a, box=a.box[:4] + (-0.20, a.box[5])) for a in ARMS]
    r = Run(pair, arms=low, lim=lim)
    r.go(steps_for(lim, 0.45, 100), lambda k: {"left": Request(moved(r.start["left"], dz=-0.45))})
    desk = [w for p in r.problems for w in p if "table" in w]
    out.append(("stops at the desk when the box allows lower", not desk and bool({"too close", "sliding along the table"} & r.notes("left")),
                f"grasp point stopped at z {r.tool('left')[0][2] * 1000:.0f} mm" + (f"; problems: {desk[:2]}" if desk else "")))

    # the hand goes below the desk (0.40 m down from the ready pose at 0.30) and 8 cm forward at once: the fingertips
    # come down to the desk and slide along it
    r = Run(pair, arms=low, lim=lim)
    n_steps = steps_for(lim, 0.45, 100)
    r.go(n_steps, lambda k: {"left": Request(moved(r.start["left"], dx=0.08 * min(1.0, k / (n_steps - 80)), dz=-0.40 * min(1.0, k / (n_steps - 80))))})
    desk = [w for p in r.problems for w in p if "table" in w]
    x = r.tool("left")[0][0] - r.start["left"][0][0]
    out.append(("slides along the desk when the hand goes below it", not desk and abs(x - 0.08) < 0.01 and "sliding along the table" in r.notes("left"),
                f"went {x * 1000:.0f} of 80 mm forward with the grasp point at z {r.tool('left')[0][2] * 1000:.0f} mm"
                + (f"; problems: {desk[:2]}" if desk else "")))

    r = Run(pair, lim=lim)
    r.go(10, lambda k: {"left": Request(moved(r.start["left"], dx=0.01))})
    before = list(r.c.q["left"])
    r.go(10, lambda k: {"left": Request(None)})
    out.append(("no hand input: let go, stays put", r.reports[10]["left"].state == "let go" and r.c.q["left"] == before and not r.c.engaged["left"],
                "arm commands unchanged after the input stopped"))

    big = [dataclasses.replace(a, box=(-1, 1, -1, 1, 0.0, 1)) for a in ARMS]
    r = Run(pair, arms=big, lim=lim)
    r.go(steps_for(lim, 0.6, 200), lambda k: {"left": Request(moved(r.start["left"], dx=0.6))})
    lo_hi = pair.joint_ranges("left")
    inside = all(lo - 1e-9 <= q <= hi + 1e-9 for rep in r.reports for q, (lo, hi) in zip(rep["left"].q[:N], lo_hi))
    qs = [READY] + [rep["left"].q[:N] for rep in r.reports]
    fastest = max(abs(b - a) for x_, y_ in zip(qs, qs[1:]) for a, b in zip(x_, y_))
    own = [w for p in r.problems for w in p if w.startswith("left")]
    out.append(("out of reach: follows as far as it goes", "out of reach by" in " ".join(x for rep in r.reports for x in rep["left"].notes)
                and inside and fastest <= lim.joint_speed * lim.dt + 1e-9 and not own,
                f"stopped {dist(r.tool('left')[0], moved(r.start['left'], dx=0.6)[0]) * 1000:.0f} mm short; joints inside their ranges; "
                f"fastest joint step {math.degrees(fastest):.2f} deg (limit {math.degrees(lim.joint_speed * lim.dt):.2f})"
                + (f"; problems: {own[:2]}" if own else "")))

    # the hand pulls back toward the operator, past the arm's own base
    r = Run(pair, lim=lim)
    r.go(steps_for(lim, 0.6), lambda k: {"left": Request(moved(r.start["left"], dx=-0.6))})
    x = r.tool("left")[0][0]
    own = [w for p in r.problems for w in p if w.startswith("left") and ("overlap" in w or "table" in w or "camera" in w)]
    out.append(("pulls back toward its base without hitting itself", not own and x < r.start["left"][0][0] - 0.1,
                f"grasp point stopped at x {x * 1000:.0f} mm (started at {r.start['left'][0][0] * 1000:.0f}; box edge {LEFT.box[0] * 1000:.0f})"
                + (f"; problems: {own[:2]}" if own else "")))

    # up toward the ext camera (it hangs at about 0.82 m, 0.2 m behind the bases, in the middle)
    r = Run(pair, arms=big, lim=lim)
    r.go(steps_for(lim, 1.0, 100), lambda k: {"left": Request(((-0.20, 0.04, 0.80), r.start["left"][1]))})
    cam = [w for p in r.problems for w in p if "camera" in w]
    out.append(("keeps clear of the ext camera", not cam,
                f"grasp point stopped at {tuple(round(v * 1000) for v in r.tool('left')[0])} mm" + (f"; problems: {cam[:2]}" if cam else "")))

    r = Run(pair, lim=lim)
    turned = (r.start["left"][0], q_mul(r.start["left"][1], q_from_rotvec((0, 0, math.radians(60)))))
    r.go(int(math.radians(60) / (lim.tool_rot_speed * lim.dt)) + 30, lambda k: {"left": Request(turned)})
    angles = [q_angle(a[1], b[1]) for a, b in zip([r.start["left"]] + [pair.fk("left", x["left"].q[:N]) for x in r.reports],
                                                     [pair.fk("left", x["left"].q[:N]) for x in r.reports])]  # fmt: skip
    w = math.degrees(max(angles)) / lim.dt
    out.append(("turns at the turn speed limit", q_angle(r.tool("left")[1], turned[1]) < math.radians(1) and w <= math.degrees(lim.tool_rot_speed) * 1.05,
                f"ends {math.degrees(q_angle(r.tool('left')[1], turned[1])):.1f} deg from the hand's angle; fastest turn {w:.0f} deg/s (limit {math.degrees(lim.tool_rot_speed):.0f})"))

    worst, gave, short = 0.0, 0, []
    for axis in ((0, 1, 0), (1, 0, 0), (0, 0, 1)):
        r = Run(pair, lim=lim)
        goal = moved(r.start["left"], dx=0.05)
        turned = (goal[0], q_mul(q_from_rotvec(tuple(math.radians(170) * v_ for v_ in axis)), r.start["left"][1]))
        r.go(int(math.radians(170) / (lim.tool_rot_speed * lim.dt)) + 150, lambda k: {"left": Request(turned)})
        worst = max(worst, dist(r.tool("left")[0], goal[0]))
        gave += "wrist at its limit" in r.notes("left")
        short.append(f"{math.degrees(q_angle(r.tool('left')[1], turned[1])):.0f}")
    # 7 mm more than the tolerance (it was 2): from the ready pose at 0.30 m (2026-12-10: joint 7 is nearer its end
    # there) the grasp point ends up to 11.1 mm from the hand's in these impossible turns, at the levels 7.5 and 15;
    # from the pose at 0.16 m it stayed within 7.
    out.append(("a turn past the wrist's range: the grasp point still follows", worst < lim.reach_tol + 0.007 and gave >= 1,
                f"grasp point at most {worst * 1000:.1f} mm from the hand's; the angle gave way for {gave} of 3 turns "
                f"(gripper angle short by {', '.join(short)} deg)"))

    r = Run(pair, lim=lim)
    r.go(int(OPEN / (lim.grip_speed * lim.dt)) + 5, lambda k: {"left": Request(r.start["left"], grip=0.0)})
    g = [x["left"].q[N] for x in r.reports]
    out.append(("gripper closes at its speed limit", g[-1] == 0.0 and max(a - b for a, b in zip([OPEN] + g, g)) <= lim.grip_speed * lim.dt + 1e-9,
                f"opening {OPEN} -> {g[-1]}" + (f" in {g.index(0.0) + 1} steps" if 0.0 in g else "")))

    r = Run(pair, lim=lim)
    r.go(steps_for(lim, 0.3), lambda k: {"left": Request(moved(r.start["left"], dy=-0.3, dz=-0.05)), "right": Request(moved(r.start["right"], dy=0.3, dz=-0.05))})
    rest = {n: pair.rest(n) for n in pair.names}
    steps, done, worse = 0, False, []
    while not done and steps < 4000:
        before = pair.clearance_problems(r.c.q)
        done, said = r.c.park_tick(rest, 0.3)
        after = pair.clearance_problems(r.c.q)
        worse += [w for w, d in after.items() if w not in before or d < before[w] - 1e-4]
        steps += 1
    out.append(("goes back to the ready pose from the middle", done and not worse,
                f"there after {steps * lim.dt:.1f} s at 0.3 rad/s; no part brought closer than allowed on the way" + (f"; {worse[:2]}" if worse else "")))

    ms = sorted(STEP_MS)
    p999 = ms[min(len(ms) - 1, int(len(ms) * 0.999))]
    out.append(("one control step for both arms is fast enough", p999 < lim.dt * 1000 / 2 and ms[-1] < lim.dt * 1000 * 2,
                f"{ms[len(ms) // 2]:.1f} ms typical, 99.9% within {p999:.1f} ms, {ms[-1]:.1f} ms worst (step is {lim.dt * 1000:.0f} ms)"))
    return out


def main(argv: list[str] | None = None) -> int:
    from nero_sim import SimNeroPair

    ap = argparse.ArgumentParser(description="drive the simulated NERO arms through every safety rule")
    ap.add_argument("--cell", type=Path, required=True, help="RoboCore's compiled cell of the lab (build/cell/<hash>)")
    ap.add_argument("--speed", type=float, default=7.5, help=f"speed level in cm/s: {', '.join(f'{s:g}' for s in SPEEDS)}")
    a = ap.parse_args(argv)
    lim = limits_at(a.speed)
    print(f"speed level: tool {lim.tool_speed:g} m/s, {math.degrees(lim.tool_rot_speed):.0f} deg/s, joints {lim.joint_speed:g} rad/s, "
          f"clearance {lim.clearance * 1000:.0f} mm")
    pair = SimNeroPair(ARMS, lim, a.cell)
    results = scenarios(pair, lim)
    for name, ok, why in results:
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {why}", flush=True)
    return 0 if all(ok for _, ok, _ in results) else 1


if __name__ == "__main__":
    sys.exit(main())
