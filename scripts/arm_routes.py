"""Saved routes: the arm goes by itself from its home pose (the NERO's `ready`) to a named spot, along a path a person
drove it with teleop once, and back the same way. The delicate part at the spot stays with teleop. Pure Python; the
arm layer is reached through the control (yam_control.BimanualControl). docs/nero_routes.md is the how-to.

A route is one file per arm and spot, `<arm>_<spot>.json` (format below, ROUTE_FORMAT): the path in joint angles
(radians, joint 1 first, as the lab's helper and RoboCore number them), simplified so it stays within SIMPLIFY_TOL
of what was driven on every joint, plus the tool's position and angle over the bench at every point, for people and
for other programs. A route always starts at home.

In a session (RouteDesk; each hand works its own arm's routes, with its thumbstick):
  - flick the stick left / right: choose the spot (the headset's status strip shows it);
  - click the stick, the arm at home: the arm goes along the saved route to the chosen spot, by itself;
  - click the stick, the arm at (or near) a spot: back to home along that spot's route;
  - during such a move: click the stick and it stops, the arm holds where it is; or press the side grip and it
    stops and the arm follows that hand from where it is (as after any press);
  - hold the stick down HOLD_S, the arm at home: recording a route to the chosen spot starts; drive the arm there
    with teleop as usual; hold the stick down again: saved (a route saved before under that name is kept as
    `<arm>_<spot>.prev.json`).
The automatic moves are made by the control's own step (BimanualControl.start_auto): the same clearance checks
(the other arm, itself, the table), the lead limit (never more than joint_lead ahead of the measured joints) and
the tracking check as teleop; the gripper is never moved by a route.
"""

from __future__ import annotations

import json
import math
import os
import re
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Sequence

ROUTE_FORMAT = "arm-route-1"
SIMPLIFY_TOL = math.radians(1.0)  # rad: the saved path is within this of the driven one, on every joint
AT_HOME = math.radians(2.0)  # rad, every joint: the arm is at home (recording and going start only there)
NEAR_JOINTS = math.radians(25.0)  # rad, every joint, and ...
NEAR_TOOL = 0.10  # m: ... the tool this close: the arm is near a spot (or home) and may go there straight first
ROUTE_SPEED = 0.35  # rad/s, the fastest joint during a route move (the real NERO helper's cap as the lab starts it)
ROUTE_TOOL_SPEED = 0.10  # m/s, the tool's top speed during a route move
STUCK_S = 3.0  # s: a route move held (too close, the arm not keeping up) this long stops
HOLD_S = 1.5  # s: the stick held down this long: record / save (shorter: a click)
FLICK_ON, FLICK_OFF = 0.7, 0.3  # stick x past FLICK_ON, after being back within FLICK_OFF: one step through the spots
NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,39}$")
FRAME = ("the world frame of the teleop (NERO: RoboCore's bench frame of the lab's cell: origin on the desk top midway "
         "between the two arm bases, x toward the wall, y toward the left arm, z up), metres; angle as a quaternion x, y, z, w")


class RouteError(ValueError):
    pass


# ---- the path ---------------------------------------------------------------------------------------------------------

def _seg_dev(p: Sequence[float], a: Sequence[float], b: Sequence[float]) -> float:
    """The largest joint difference between p and the closest point of the straight joint-space segment a-b."""
    d = [y - x for x, y in zip(a, b)]
    dd = sum(v * v for v in d)
    t = 0.0 if dd <= 0 else min(1.0, max(0.0, sum((pi - ai) * di for pi, ai, di in zip(p, a, d)) / dd))
    return max(abs(pi - (ai + t * di)) for pi, ai, di in zip(p, a, d))


def simplify(points: Sequence[Sequence[float]], tol: float = SIMPLIFY_TOL) -> list[int]:
    """Indices of the points kept (Ramer-Douglas-Peucker in joint space, largest joint difference): every dropped
    point is within tol of the straight segment between the kept points around it; the first and last are kept."""
    n = len(points)
    if n <= 2:
        return list(range(n))
    keep, stack = {0, n - 1}, [(0, n - 1)]
    while stack:
        i, j = stack.pop()
        worst, k = -1.0, -1
        for m in range(i + 1, j):
            e = _seg_dev(points[m], points[i], points[j])
            if e > worst:
                worst, k = e, m
        if worst > tol:
            keep.add(k)
            stack += [(i, k), (k, j)]
    return sorted(keep)


class PathWalker:
    """Walks a command along a joint-space path at joint_speed (the fastest joint) and, with fk, at most tool_speed
    for the tool. propose() says where the command goes this step; commit() advances only when the control made
    exactly that step (a step it held or cut is proposed again: the walk waits, it never cuts a corner)."""

    def __init__(self, points: Sequence[Sequence[float]], joint_speed: float, dt: float,
                 fk: Callable[[Sequence[float]], Any] | None = None, tool_speed: float | None = None):
        if not points:
            raise RouteError("an empty path")
        self.pts = [list(map(float, p)) for p in points]
        self.speed, self.dt, self.fk, self.tool_speed = joint_speed, dt, fk, tool_speed
        self.i, self.pos = 0, None  # the next point to reach; where the walk is (None: not started)
        self._next: tuple | None = None
        self.total = sum(max(abs(a - b) for a, b in zip(p, q)) for p, q in zip(self.pts, self.pts[1:]))

    def _advance(self, q: list[float], i: int, budget: float) -> tuple[list[float], int, float]:
        """-> (where, next point, how much of the budget was used)."""
        used = 0.0
        while i < len(self.pts):
            tgt = self.pts[i]
            d = max(abs(a - b) for a, b in zip(q, tgt))
            if d <= budget - used + 1e-12:
                q, used, i = list(tgt), used + d, i + 1
                continue
            k = (budget - used) / d
            return [a + (b - a) * k for a, b in zip(q, tgt)], i, budget
        return q, i, used

    def propose(self, q_now: Sequence[float]) -> list[float]:
        start = list(self.pos if self.pos is not None else q_now)
        budget = self.speed * self.dt
        q, i, used = self._advance(start, self.i, budget)
        if self.fk is not None and self.tool_speed:
            p0, most = self.fk(start)[0], self.tool_speed * self.dt
            for _ in range(8):  # shorter until the tool's step fits (a step round a corner is not straight: a few tries)
                moved = math.dist(self.fk(q)[0], p0)
                if moved <= most:
                    break
                q, i, used = self._advance(start, self.i, used * 0.98 * most / moved)
            else:
                q, i = start, self.i  # nothing small enough found: this step waits
        self._next = (q, i)
        return q

    def commit(self, q_done: Sequence[float]) -> None:
        if self._next is not None and max(abs(a - b) for a, b in zip(q_done, self._next[0])) < 1e-9:
            self.pos, self.i = self._next
        self._next = None

    @property
    def done(self) -> bool:
        return self.i >= len(self.pts)

    def progress(self) -> float:
        if self.pos is None or self.total <= 0:
            return 1.0 if self.done else 0.0
        left = (max(abs(a - b) for a, b in zip(self.pos, self.pts[self.i])) if not self.done else 0.0) + sum(
            max(abs(a - b) for a, b in zip(p, q)) for p, q in zip(self.pts[self.i:], self.pts[self.i + 1:]))
        return max(0.0, min(1.0, 1.0 - left / self.total))


# ---- the files --------------------------------------------------------------------------------------------------------

@dataclass
class Route:
    spot: str
    arm: str
    path: list[list[float]]  # joints per point (rad), from home to the spot
    tool: list[dict] = field(default_factory=list)  # per point: {"xyz_m": [...], "quat_xyzw": [...]}
    grip: list[float] = field(default_factory=list)  # per point: the gripper opening 0..1 as driven (never replayed)
    meta: dict = field(default_factory=dict)

    @property
    def end(self) -> list[float]:
        return self.path[-1]

    def to_json(self) -> dict:
        return {"format": ROUTE_FORMAT, "spot": self.spot, "arm": self.arm, **self.meta,
                "joints": f"radians, joint 1 to joint {len(self.path[0])} of the {self.arm} arm (as the lab's helper and RoboCore number them)",
                "tool_frame": FRAME, "starts_at": "home (the NERO: its ready pose)",
                "points": [{"q": [round(v, 6) for v in q], **({"tool": t} if t else {}), **({"grip": round(g, 3)} if g is not None else {})}
                           for q, t, g in zip(self.path, self.tool or [None] * len(self.path), self.grip or [None] * len(self.path))]}

    @staticmethod
    def from_json(d: dict, n_joints: int | None = None) -> "Route":
        if d.get("format") != ROUTE_FORMAT:
            raise RouteError(f"not a route file (format {d.get('format')!r}, expected {ROUTE_FORMAT!r})")
        pts = d.get("points") or []
        path = [list(map(float, p["q"])) for p in pts]
        if len(path) < 2:
            raise RouteError("a route needs at least two points")
        n = n_joints or len(path[0])
        if any(len(q) != n or not all(math.isfinite(v) for v in q) for q in path):
            raise RouteError(f"every point needs {n} finite joint angles")
        meta = {k: v for k, v in d.items() if k not in ("format", "spot", "arm", "points", "joints", "tool_frame", "starts_at")}
        return Route(str(d["spot"]), str(d["arm"]), path, [p.get("tool") for p in pts], [p.get("grip") for p in pts], meta)


def route_path(folder: Path, arm: str, spot: str) -> Path:
    return Path(folder) / f"{arm}_{spot}.json"


def load_routes(folder: Path | None, arm: str, n_joints: int, ranges: Sequence[tuple[float, float]] | None = None,
                home: Sequence[float] | None = None) -> tuple[dict[str, Route], list[str]]:
    """{spot: Route} for one arm from <folder>/<arm>_*.json, and what was wrong with the files left out."""
    out, bad = {}, []
    if folder is None or not Path(folder).is_dir():
        return out, bad
    for f in sorted(Path(folder).glob(f"{arm}_*.json")):
        if f.name.endswith(".prev.json"):
            continue
        try:
            r = Route.from_json(json.loads(f.read_text()), n_joints)
            if r.arm != arm or f.name != f"{arm}_{r.spot}.json":
                raise RouteError(f"its arm/spot ({r.arm}/{r.spot}) do not match its name")
            if ranges is not None:
                for q in r.path:
                    for j, (v, (lo, hi)) in enumerate(zip(q, ranges)):
                        if not lo - 1e-6 <= v <= hi + 1e-6:
                            raise RouteError(f"joint {j + 1} at {math.degrees(v):.1f} deg, outside its range")
            if home is not None and max(abs(a - b) for a, b in zip(r.path[0], home)) > AT_HOME + 1e-6:
                raise RouteError("it does not start at home")
            out[r.spot] = r
        except (OSError, ValueError, KeyError, TypeError) as e:
            bad.append(f"{f.name}: {e}")
    return out, bad


def save_route(folder: Path, r: Route) -> Path:
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    p = route_path(folder, r.arm, r.spot)
    if p.exists():
        os.replace(p, p.with_name(p.name[:-5] + ".prev.json"))
    tmp = p.with_name(p.name + ".tmp")
    tmp.write_text(json.dumps(r.to_json(), indent=1) + "\n")
    os.replace(tmp, p)
    return p


# ---- the desk: each hand's stick works its own arm's routes ----------------------------------------------------------

class _Stick:
    """Click (pressed and released within HOLD_S), hold (HOLD_S down: fires once) and flicks, from one hand's stick."""

    def __init__(self) -> None:
        self.down_since: int | None = None
        self.held_fired = False
        self.flick_ready = False

    def step(self, x: float | None, click: bool | None, now_ns: int) -> tuple[str | None, int]:
        """-> (event: "click" | "hold" | None, flick: -1 / 0 / +1)."""
        flick = 0
        if x is None:
            self.flick_ready = False
        elif abs(x) <= FLICK_OFF:
            self.flick_ready = True
        elif abs(x) >= FLICK_ON and self.flick_ready:
            self.flick_ready, flick = False, 1 if x > 0 else -1
        ev = None
        if click:
            if self.down_since is None:
                self.down_since, self.held_fired = now_ns, False
            elif not self.held_fired and now_ns - self.down_since >= HOLD_S * 1e9:
                self.held_fired, ev = True, "hold"
        else:
            if self.down_since is not None and not self.held_fired and click is not None:
                ev = "click"
            self.down_since = None
        return ev, flick

    def reset(self) -> None:
        self.down_since, self.held_fired, self.flick_ready = None, False, False


class RouteDesk:
    """One session's routes for every arm: choosing, going, coming back, recording. tick() before the control step
    (reads the sticks, starts and stops moves), after_step() after it (records, notices moves that ended)."""

    def __init__(self, control: Any, folder: Path | None, spots: Sequence[str], home: dict[str, Sequence[float]],
                 speed: float = ROUTE_SPEED, tool_speed: float = ROUTE_TOOL_SPEED, log: Callable[[str], None] = print,
                 meta: dict | None = None):
        self.c, self.folder, self.home, self.log = control, Path(folder) if folder else None, home, log
        self.speed, self.tool_speed, self.meta = min(speed, control.lim.joint_speed), tool_speed, meta or {}
        self.spots_cfg = [s for s in spots if NAME_RE.match(s)]
        self.routes: dict[str, dict[str, Route]] = {}
        for n in control.arms:
            self.routes[n], bad = load_routes(self.folder, n, control.N, control.pair.joint_ranges(n), home[n])
            for b in bad:
                log(f"route left out: {b}")
        self.sel = {n: 0 for n in control.arms}
        self.stick = {n: _Stick() for n in control.arms}
        self.rec: dict[str, dict | None] = {n: None for n in control.arms}
        self.moving: dict[str, str] = {n: "" for n in control.arms}  # "to <spot>" / "back from <spot>" / "home" / ""
        self.note: dict[str, tuple[str, int]] = {n: ("", 0) for n in control.arms}  # (what happened, until ns)
        self.grip: dict[str, float | None] = {n: None for n in control.arms}  # the side grip now (None: no input)
        self.grip_low = {n: False for n in control.arms}  # the side grip was let go since this move started
        self.events: list[dict] = []  # for the demo recorder: what the desk did, in order

    # -- what there is --
    def spots(self, n: str) -> list[str]:
        return self.spots_cfg + sorted(s for s in self.routes[n] if s not in self.spots_cfg)

    def chosen(self, n: str) -> str | None:
        s = self.spots(n)
        return s[self.sel[n] % len(s)] if s else None

    def _say(self, n: str, what: str, now: int, secs: float = 4.0) -> None:
        self.note[n] = (what, now + int(secs * 1e9))
        self.log(f"{n} arm: {what}")
        self.events.append({"t": now, "arm": n, "what": what})

    def _q(self, n: str) -> list[float]:
        return list(self.c.q[n][:self.c.N])

    def _off(self, n: str, q: Sequence[float]) -> float:
        return max(abs(a - b) for a, b in zip(self._q(n), q))

    def _near(self, n: str, q: Sequence[float]) -> bool:
        if self._off(n, q) > NEAR_JOINTS:
            return False
        fk = self.c.pair.fk
        return math.dist(fk(n, self._q(n))[0], fk(n, list(q))[0]) <= NEAR_TOOL

    def at_home(self, n: str) -> bool:
        return self._off(n, self.home[n]) <= AT_HOME

    def where(self, n: str) -> str | None:
        """The spot whose route end the arm is at or near (the nearest), or None."""
        near = [(self._off(n, r.end), s) for s, r in self.routes[n].items() if self._near(n, r.end)]
        return min(near)[1] if near else None

    # -- moves --
    def _go(self, n: str, pts: list[list[float]], label: str, now: int) -> None:
        w = PathWalker(pts, self.speed, self.c.lim.dt, (lambda q, n=n: self.c.pair.fk(n, q)), self.tool_speed)
        self.c.start_auto(n, w, label)
        self.moving[n], self.grip_low[n] = label, (self.grip[n] or 0.0) < 0.5
        self._say(n, f"{label}: started", now, 2.0)

    def stop(self, n: str, why: str, now: int) -> None:
        if self.moving[n]:
            self.c.stop_auto(n)
            self._say(n, f"{self.moving[n]}: stopped ({why})", now, 6.0)
            self.moving[n] = ""

    def go_to(self, n: str, target: str, now: int) -> str:
        """Start a move of arm n to a spot (from home, along its route) or `home` (from a spot, back along its route; from
        near home, straight). Returns '' when it started, else why not ("already there" when it is)."""
        if self.moving[n]:
            return "it is moving already"
        if self.rec[n] is not None:
            return f"it is recording a route to {self.rec[n]['spot']}"
        if self.c.engaged[n]:
            return "the side grip holds it: release the side grip first"
        if target == "home":
            if self.at_home(n):
                return "already there"
            at = self.where(n)
            if at is not None:  # back: straight to the route's end first (a short way), then the route backwards
                self._go(n, [self.routes[n][at].end] + self.routes[n][at].path[::-1], f"back from {at}", now)
            elif self._near(n, self.home[n]):
                self._go(n, [list(self.home[n])], "home", now)
            else:
                return "not at home or near a saved spot: drive it back near home (or near a spot) first"
            return ""
        if target not in self.routes[n]:
            return f"no route to {target} for the {n} arm yet: hold the stick down {HOLD_S:g} s at home to record one"
        if not self.at_home(n):
            at = self.where(n)
            if at == target and self._off(n, self.routes[n][at].end) <= AT_HOME:
                return "already there"
            return "a route starts at home: " + (f"the arm is at {at}, bring it home first" if at else
                                                 f"the arm is {math.degrees(self._off(n, self.home[n])):.0f} deg from home")
        self._go(n, self.routes[n][target].path, f"to {target}", now)
        return ""

    def click(self, n: str, now: int) -> None:
        if self.moving[n]:
            self.stop(n, "stick clicked", now)
            return
        if self.rec[n] is not None:
            self._say(n, f"recording {self.rec[n]['spot']}: hold the stick down {HOLD_S:g} s to save it", now)
            return
        if self.c.engaged[n] or self.grip[n] is None or self.grip[n] >= 0.5:
            self._say(n, "release the side grip first: a route move starts with the arm let go", now)
            return
        spot = self.chosen(n)
        if self.at_home(n) and spot is None:
            self._say(n, "no spots: name them in NERO_SPOTS", now)
            return
        why = self.go_to(n, spot if self.at_home(n) else "home", now)
        if why and why != "already there":
            self._say(n, why, now, 6.0)

    def hold(self, n: str, now: int) -> None:
        if self.moving[n]:
            return
        r = self.rec[n]
        if r is None:
            spot = self.chosen(n)
            if spot is None:
                self._say(n, "no spots: name them in NERO_SPOTS", now)
            elif not self.at_home(n):
                self._say(n, f"a route starts at home: bring the arm home first (it is {math.degrees(self._off(n, self.home[n])):.0f} deg off)", now, 6.0)
            elif self.folder is None:
                self._say(n, "routes are not saved in this session (no routes folder)", now)
            else:
                self.rec[n] = {"spot": spot, "t0": now, "q": [self._q(n)], "grip": [self.c.q[n][self.c.N]]}
                self._say(n, f"recording a route to {spot}: drive the arm there, then hold the stick down {HOLD_S:g} s", now, 6.0)
            return
        self.rec[n] = None
        q, grip = r["q"], r["grip"]
        keep = simplify(q)
        path = [q[i] for i in keep]
        if max(abs(a - b) for a, b in zip(path[0], path[-1])) < math.radians(3.0) or len(path) < 2:
            self._say(n, f"not saved: the arm is still at home (a route to {r['spot']} goes somewhere)", now, 6.0)
            return
        path[0] = list(self.home[n])  # it starts exactly at home (it started within AT_HOME of it)
        fk = self.c.pair.fk
        tool = []
        for p in path:
            pos, quat = fk(n, p)
            tool.append({"xyz_m": [round(v, 4) for v in pos], "quat_xyzw": [round(v, 5) for v in quat]})
        route = Route(r["spot"], n, path, tool, [grip[i] for i in keep],
                      {**self.meta, "recorded": time.strftime("%Y-%m-%d %H:%M:%S"), "driven_s": round((now - r["t0"]) / 1e9, 1),
                       "simplified": f"{len(path)} of {len(q)} points, within {math.degrees(SIMPLIFY_TOL):g} deg of the driven path"})
        try:
            p = save_route(self.folder, route)
        except OSError as e:
            self._say(n, f"route to {r['spot']} NOT saved: {e}", now, 8.0)
            return
        self.routes[n][r["spot"]] = route
        self._say(n, f"route to {r['spot']} saved ({len(path)} points, {p.name})", now, 6.0)

    # -- every step --
    def tick(self, views: dict, now: int) -> None:
        for n in self.c.arms:
            v = views.get(n)
            s = None if v is None else v.sample
            ok = s is not None and s.available
            ev, flick = self.stick[n].step(getattr(s, "stick_x", None) if ok else None,
                                           getattr(s, "stick_click", None) if ok else None, now)
            self.grip[n] = s.grip if ok else None
            if self.moving[n] and self.grip[n] is not None:
                if self.grip[n] < 0.5:
                    self.grip_low[n] = True
                elif self.grip[n] >= 0.8 and self.grip_low[n]:  # a press: the move stops, the press takes the arm
                    self.stop(n, "side grip pressed", now)
                    continue
            if flick and not self.moving[n] and self.rec[n] is None and self.spots(n):
                self.sel[n] = (self.sel[n] + flick) % len(self.spots(n))
            if ev == "click":
                self.click(n, now)
            elif ev == "hold":
                self.hold(n, now)

    def after_step(self, reports: dict, now: int) -> None:
        for n in self.c.arms:
            if self.rec[n] is not None:
                if self.c.fault:
                    self.rec[n] = None
                    self._say(n, "recording dropped: the arms were stopped", now, 6.0)
                else:
                    self.rec[n]["q"].append(self._q(n))
                    self.rec[n]["grip"].append(self.c.q[n][self.c.N])
            if self.moving[n] and self.c.auto.get(n) is None:  # the control ended it: there, or stopped
                said = self.c.auto_said.get(n, "")
                self._say(n, f"{self.moving[n]}: {said or 'there'}", now, 6.0)
                self.moving[n] = ""

    def end(self, now: int) -> None:
        """The session ends: a recording is dropped, a move stops."""
        for n in self.c.arms:
            if self.rec[n] is not None:
                self.rec[n] = None
                self._say(n, "recording dropped: the session ended", now)
            self.stop(n, "the session ends", now)

    def return_home(self, now: int) -> list[str]:
        """At the end: an arm at a spot goes back along its route (the lowering then starts at home). -> the arms sent."""
        sent = []
        for n in self.c.arms:
            at = None if self.at_home(n) else self.where(n)
            if at is not None:
                self._go(n, [self.routes[n][at].end] + self.routes[n][at].path[::-1], f"back from {at}", now)
                sent.append(n)
        return sent

    def status(self, now: int) -> str:
        parts = []
        for n in self.c.arms:
            note, until = self.note[n]
            if self.moving[n]:
                w = self.c.auto.get(n)
                pct = f" [{w.progress() * 100:.0f}%]" if w is not None else ""  # in brackets: the terminal shows a line only when the rest changes
                s = f"{n} arm: {self.moving[n].upper()}{pct} (click/grip: stop)"
            elif self.rec[n] is not None:
                s = f"{n} arm: RECORDING {self.rec[n]['spot']} [{(now - self.rec[n]['t0']) / 1e9:.0f} s] (hold stick: save)"
            else:
                spot = self.chosen(n)
                at = None if self.at_home(n) else self.where(n)
                if at is not None:
                    s = f"{n} arm: at {at} (click: back home)"
                elif spot is None:
                    s = f"{n} arm: no spots"
                elif self.at_home(n):
                    s = f"{n} arm: >{spot} " + ("(click: go)" if spot in self.routes[n] else "(no route; hold stick: record)")
                else:
                    s = f"{n} arm: >{spot}"
            if note and now < until:
                s += f" [{note[:90]}]"
            parts.append(s)
        return " | ".join(parts)
