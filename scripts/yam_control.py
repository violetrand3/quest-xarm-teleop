"""Bimanual YAM: one control step for both arms. Pure Python; the arms are reached through `pair`.

`pair` is the arm layer (yam_sim.SimYamPair today; the real arms later) and provides:
    names                          the arms, e.g. ("left", "right")
    n_arm                          optional: arm joints per arm (default 6, the YAM; the NERO has 7)
    joint_ranges(name)             [(lo, hi)] of the n_arm arm joints, rad
    joints(name)                   measured [n_arm joints + gripper opening 0..1]
    fk(name, q6)                   tool (grasp point) pose in the world frame
    solve(name, pose, q6_init)     (q6, position error m, rotation error rad): the IK, from q6_init
    clearance_problems(q_by_name)  {what: distance m} for every pair of parts closer than allowed
    approach_direction(q_by_name, name)   optional: the unit vector along which `name` gets further from the other arm
                                   where the two are too close, or None
    command(name, q)               n_arm joints + gripper opening
Every step every arm is commanded: an arm that is idle or held gets its last command again, so it stays put.

Per step, for each engaged arm with a request: TargetLimiter -> IK -> joint_step (yam_limits). Then the
proposed joints of both arms are checked together: a move that brings any two parts (the two arms, an arm and
itself, an arm and the table) closer than allowed, and closer than they already are, is not made; the other
arm still moves if its own move is fine. A request missing for an engaged arm (input lost) lets that arm go.
A joint measured further than track_err from its command (real arms) stops both arms where they are, latched.

An arm can also move by itself along a joint-space path (start_auto: a saved route, arm_routes.py): its command
steps along the path under the same rules (the clearance check with the other arm, itself and the table; never more
than joint_lead ahead of the measured joints; the tracking check), it is not engaged meanwhile, and its gripper stays
as it is. A step the rules hold is made later (the path waits, it never cuts a corner); held STUCK_S, the move stops.
"""

from __future__ import annotations

import math

import collections
from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

from teleop_rotation import q_angle, q_step_toward
from yam_limits import JointStep, TargetLimiter, dist, joint_step
from yam_setup import ArmSetup, Limits

FLOOR_GAP = 0.001  # m: sliding along the table, the target is kept this far above where the fingertips touch
FLOOR_MAX_STEP = 0.03  # m: a step that would press in further than this is not raised (it is refused)
FLOOR_SINK = 0.01  # m/s: how fast the remembered touching height sinks when the fingertips no longer touch
FLOOR_NEAR = 0.10  # m: the grasp point lower than this above the table: the fingertips may reach it
FLOOR_FORGET = 0.02  # m: the hand this far above the remembered height: forgotten
GRIP_KEEP = None  # a request's grip of None keeps the gripper's current command


@dataclass
class Request:
    pose: Any = None  # ((x, y, z), (qx, qy, qz, qw)) in the world frame, or None (no input this step)
    grip: float | None = GRIP_KEEP  # gripper opening 0..1


@dataclass
class ArmReport:
    state: str  # "idle" | "following" | "held" | "let go" | "fault" | "parking"
    q: list[float]  # what was commanded this step (n_arm joints + gripper)
    target: Any = None
    notes: list[str] = field(default_factory=list)
    reach_err_m: float = 0.0


class BimanualControl:
    def __init__(self, pair: Any, arms: Sequence[ArmSetup], lim: Limits):
        self.pair, self.lim = pair, lim
        self.N = int(getattr(pair, "n_arm", 6))  # arm joints per arm (6 on the YAM, 7 on the NERO); the gripper opening follows them
        self.arms = {a.name: a for a in arms}
        assert set(self.arms) == set(pair.names), "the arm layer and the setup name different arms"
        self.limiter = {n: TargetLimiter(a.box, lim) for n, a in self.arms.items()}
        self.q = {n: list(pair.joints(n)) for n in self.arms}  # last command per arm: n_arm joints + gripper
        self.engaged = {n: False for n in self.arms}
        self.floor: dict[str, float | None] = {n: None for n in self.arms}  # the target height at which this arm's fingertips touch the table (while it slides along it)
        self.fault = ""
        self._recent = {n: collections.deque([list(self.q[n][:self.N])], maxlen=max(2, round(0.5 / lim.dt))) for n in self.arms}
        self.auto: dict[str, Any] = {n: None for n in self.arms}  # a path walker (arm_routes.PathWalker) while the arm moves by itself
        self.auto_label = {n: "" for n in self.arms}
        self.auto_said = {n: "" for n in self.arms}  # how the last move ended ("" = it got there)
        self._auto_held = {n: 0 for n in self.arms}
        self._auto_stuck = {n: 0 for n in self.arms}

    # --- moves by themselves (saved routes) ---------------------------------------------------------------------
    def start_auto(self, name: str, walker: Any, label: str = "", stuck_s: float = 3.0) -> None:
        """From the next step the arm's command walks `walker` (propose(q) / commit(q) / done); the arm is let go."""
        self.engaged[name] = False
        self.auto[name], self.auto_label[name], self.auto_said[name] = walker, label, ""
        self._auto_held[name], self._auto_stuck[name] = 0, max(1, round(stuck_s / self.lim.dt))

    def stop_auto(self, name: str, said: str = "stopped") -> None:
        """The move ends where the command is: the arm holds there."""
        if self.auto[name] is not None:
            self.auto[name], self.auto_said[name] = None, said

    # --- clutch ---------------------------------------------------------------------------------------------
    def engage(self, name: str) -> list[str]:
        if self.fault:
            return [f"not engaged: {self.fault}"]
        if self.auto[name] is not None:  # the grip during a move by itself: it stops; the next press takes the arm
            self.stop_auto(name, "stopped by the side grip")
            return ["not engaged: the arm was moving by itself and has stopped; release the side grip and press it again"]
        self.engaged[name] = True
        self.floor[name] = None
        return self.limiter[name].reset(self.pair.fk(name, self.q[name][:self.N]))

    def release(self, name: str) -> None:
        self.engaged[name] = False

    # --- one step -------------------------------------------------------------------------------------------
    def tick(self, requests: Mapping[str, Request]) -> dict[str, ArmReport]:
        if not self.fault:
            self._check_tracking()
        if self.fault:
            for n in self.arms:
                self.stop_auto(n, "stopped: " + self.fault.split(":")[0])
                self.pair.command(n, self.q[n])
            return {n: ArmReport("fault", list(self.q[n]), notes=[self.fault]) for n in self.arms}

        reports: dict[str, ArmReport] = {}
        proposal = {n: list(self.q[n]) for n in self.arms}
        for n in self.arms:
            if self.auto[n] is not None:  # moving by itself: the walk's next step; the gripper stays as it is
                reports[n] = self._auto_step(n, proposal[n])
                continue
            req = requests.get(n)
            if req is not None and req.grip is not None:  # the gripper follows the trigger, engaged or not
                g = min(max(req.grip, 0.0), 1.0)
                step = self.lim.grip_speed * self.lim.dt
                proposal[n][self.N] = self.q[n][self.N] + max(-step, min(step, g - self.q[n][self.N]))
            if not self.engaged[n]:
                reports[n] = ArmReport("idle", proposal[n])
                continue
            if req is None or req.pose is None:
                self.engaged[n] = False
                reports[n] = ArmReport("let go", proposal[n], notes=["no hand input: the arm is let go and stays where it is"])
                continue
            q6 = self.q[n][:self.N]
            want, floor = req.pose, self.floor[n]
            if floor is not None and want[0][2] > floor + FLOOR_FORGET:
                floor = self.floor[n] = None  # the hand is well above the table again
            if floor is not None and want[0][2] < floor:  # the hand is below the table: the arm slides along it
                want = ((want[0][0], want[0][1], floor), want[1])
            ts = self.limiter[n].step(want, self.pair.fk(n, q6))
            if ts.glitch:
                self.engaged[n] = False
                reports[n] = ArmReport("let go", proposal[n], notes=[ts.glitch + ": the arm is let go; release and grip again"])
                continue
            notes = list(ts.notes)
            js, e_pos, gave = self._solve(n, ts.target, q6)
            # A step that would press this arm's fingertips into the table used to be refused whole (_keep_clear), so
            # the arm stood still, sideways too, until the hand came back up: 136 of 178 held moments in one session
            # of picking from a tray (2026-11-25). Now the same step is tried with the target raised by what it would
            # press in: the arm slides along the table and follows the hand sideways. _keep_clear still checks what
            # is commanded; if the raised step presses in too, it is refused as before.
            # Looked at only with the grasp point within FLOOR_NEAR of the table (the fingertips reach a few cm past
            # it): the look costs a clearance check, which on every step made the steps half as long again.
            up = self._into_the_table(n, js.q) if js.q is not None and ts.target[0][2] < FLOOR_NEAR else 0.0
            if 0.0 < up <= FLOOR_MAX_STEP:
                raised = ((ts.target[0][0], ts.target[0][1], ts.target[0][2] + up + FLOOR_GAP), ts.target[1])
                js2, e2, gave2 = self._solve(n, raised, q6)
                if js2.q is not None and not self._into_the_table(n, js2.q):
                    js, e_pos, gave, self.floor[n] = js2, e2, gave2, raised[0][2]
                    self.limiter[n].target, self.limiter[n].vel = raised, (self.limiter[n].vel[0], self.limiter[n].vel[1], 0.0)
                    ts.target = raised
                    notes.append("sliding along the table")
            elif self.floor[n] is not None:  # no longer touching: the floor sinks slowly, to find the table again
                self.floor[n] -= FLOOR_SINK * self.lim.dt
            if js.q is not None and gave:
                notes.append(f"wrist at its limit: following the position, the gripper angle {math.degrees(gave):.0f} deg short")
            if js.q is not None and e_pos > self.lim.reach_tol:
                notes.append(f"out of reach by {e_pos * 1000:.0f} mm: following as far as it goes")
            notes += js.notes
            if js.q is None:
                reports[n] = ArmReport("held", proposal[n], ts.target, notes + [js.refused], e_pos)
                continue
            proposal[n][:self.N] = js.q
            reports[n] = ArmReport("following", proposal[n], ts.target, notes, e_pos)

        if self.lim.joint_lead > 0:  # real arms that cannot follow every command at once (the NERO): wait for them
            for n in self.arms:
                if reports[n].state == "following":
                    self._lead_limit(n, proposal[n], reports[n])
        self._keep_clear(proposal, reports)
        for n in self.arms:
            self.q[n] = list(reports[n].q)
            self.pair.command(n, self.q[n])
            self._recent[n].append(list(self.q[n][:self.N]))
            if self.auto[n] is not None:
                self._auto_after(n, reports[n])
        return reports

    def _auto_step(self, n: str, q: list) -> ArmReport:
        """The walk's proposal, whole or not at all: a step that would run more than joint_lead ahead of the measured
        joints waits (cutting it joint by joint would leave the path)."""
        p = self.auto[n].propose(self.q[n][:self.N])
        notes = [f"moving by itself ({self.auto_label[n]})" if self.auto_label[n] else "moving by itself"]
        if self.lim.joint_lead > 0:
            meas, lead = self.pair.joints(n), self.lim.joint_lead
            if any(not min(meas[i] - lead, self.q[n][i]) - 1e-12 <= p[i] <= max(meas[i] + lead, self.q[n][i]) + 1e-12 for i in range(self.N)):
                return ArmReport("auto", q, notes=notes + ["waiting for the arm to catch up"])
        q[:self.N] = p
        return ArmReport("auto", q, notes=notes)

    def _auto_after(self, n: str, r: ArmReport) -> None:
        w = self.auto[n]
        w.commit(self.q[n][:self.N])
        if r.state == "held" or "waiting for the arm to catch up" in r.notes:
            r.state = "auto"  # held by a rule: the walk waits (the report says why)
            self._auto_held[n] += 1
            if self._auto_held[n] >= self._auto_stuck[n]:
                self.stop_auto(n, f"stopped: held {self._auto_held[n] * self.lim.dt:.0f} s ({'; '.join(r.notes[1:]) or 'held'})")
            return
        self._auto_held[n] = 0
        if w.done:
            self.auto[n], self.auto_said[n] = None, ""

    def _solve(self, n: str, target: tuple, q6: list[float]):
        """-> (JointStep, position error of its pose m, the gripper angle given way rad or 0).

        The IK weighs the gripper's position and angle equally. When the full pose is out of reach (usually the
        wrist at an end stop) it would trade position for angle, and step by step take the tool AWAY from the hand
        (in simulation, 2026-11-18: 60 cm away, following a turn about the vertical). So: the full answer, and one
        where the angle gives way to the position (orientation weight wrist_give); of those that are real steps
        (joint_step passes them) the one closest to the hand is taken; and a step that would leave the tool further
        from the hand than now, beyond reach_tol, is not taken: the arm holds."""
        tool = self.pair.fk(n, q6)
        now = dist(tool[0], target[0])
        refused = None
        # Near full stretch, a target far ahead makes the IK jump to another arm posture (refused); a target part of
        # the way there usually does not: the arm creeps on toward the edge of its reach (at speed level 50 it was
        # held 5 cm short until the hand came back, 2026-11-18).
        for f in (1.0, 0.4):  # at most three IK solves per arm and step (a step has 20 ms for both arms)
            part = target if f == 1.0 else (tuple(a + (b - a) * f for a, b in zip(tool[0], target[0])),
                                             q_step_toward(tool[1], target[1], q_angle(tool[1], target[1]) * f))
            best, js = self._candidates(n, part, q6, give=f == 1.0)
            if best is not None:
                break
            refused = refused or js
        if best is None:
            # The hand turned to where the wrist cannot follow without another arm posture (one stop of 7 s on
            # 2026-11-25, the right wrist's joint 5 at its end stop). The gripper keeps the angle it has and the
            # position still follows; the angle comes back when the hand turns back.
            q_ik, e_keep, _ = self.pair.solve(n, (target[0], tool[1]), q6)
            js = joint_step(q6, q_ik, self.pair.joint_ranges(n), self.lim)
            if js.q is None:
                return refused, now, 0.0  # refused (another arm posture): it says why
            best, f = (js, e_keep, max(q_angle(tool[1], target[1]), 1e-6)), 0.0
        if best[1] <= self.lim.reach_tol and not best[2] and f == 1.0:
            return best[0], best[1], 0.0  # the whole pose is reached
        # where the step actually takes the tool (joint_step may have slowed or cut it)
        e_step = dist(self.pair.fk(n, best[0].q)[0], target[0])
        if e_step > max(now, self.lim.reach_tol) + 1e-4:
            return JointStep(None, best[0].notes, f"would take the gripper away from the hand ({e_step * 1000:.0f} mm off, now "
                             f"{now * 1000:.0f} mm): held; turn the hand back"), now, 0.0  # fmt: skip
        return best[0], e_step, best[2]

    def _candidates(self, n: str, target: tuple, q6: list[float], give: bool = True):
        """-> ((JointStep, position error, angle given way) of the best real step toward target, or None; the full
        answer's JointStep). The full answer, and if it misses the pose, the angle-giving-way one."""
        ranges = self.pair.joint_ranges(n)
        q_ik, e_pos, e_rot = self.pair.solve(n, target, q6)
        js = joint_step(q6, q_ik, ranges, self.lim)
        if js.q is not None and e_pos <= self.lim.reach_tol and e_rot <= self.lim.reach_tol_rot:
            return (js, e_pos, 0.0), js
        best = (js, e_pos, 0.0) if js.q is not None else None
        if not give:
            return best, js
        q_g, e_pos_g, e_rot_g = self.pair.solve(n, target, q6, orientation_cost=self.lim.wrist_give)
        js_g = joint_step(q6, q_g, ranges, self.lim)
        if js_g.q is not None and (best is None or e_pos_g < best[1] - 0.001):
            best = (js_g, e_pos_g, e_rot_g)
        return best, js

    # --- lowering to rest (every way a session ends) ---------------------------------------------------------
    def park_tick(self, rest: Mapping[str, Sequence[float]], joint_speed: float, grip_max: float | None = None) -> tuple[bool, dict[str, str]]:
        """One step of lowering both arms to their rest poses (n_arm joints each). A gripper more open than grip_max is
        closed to it at the gripper speed limit (None: grippers stay as they are).

        Both arms are let go first. Each arm's joints move straight toward rest, the largest change limited to
        joint_speed * dt, under the same rule as teleop: no step may bring parts closer than allowed and closer
        than they are. An arm whose step is refused waits while the other moves (usually out of its way).
        Returns (both at rest, {arm: what it did})."""
        for n in self.arms:
            self.engaged[n] = False
            self.stop_auto(n, "stopped: the arms are lowered to rest")
        step = joint_speed * self.lim.dt
        proposal, said = {}, {}
        for n in self.arms:
            q = list(self.q[n])
            d = [r - a for a, r in zip(q[:self.N], rest[n])]
            m = max(abs(x) for x in d)
            k = 1.0 if m <= step else step / m
            q[:self.N] = [a + x * k for a, x in zip(q[:self.N], d)]
            if grip_max is not None and q[self.N] > grip_max:
                q[self.N] = max(grip_max, q[self.N] - self.lim.grip_speed * self.lim.dt)
            proposal[n] = q
            said[n] = "lowering"
        reports = {n: ArmReport("parking", list(proposal[n])) for n in self.arms}
        self._keep_clear(proposal, reports)
        for n in self.arms:
            self.q[n] = list(reports[n].q)
            self.pair.command(n, self.q[n])
            if reports[n].state == "held":
                said[n] = "waiting: " + "; ".join(reports[n].notes)
            elif max(abs(a - r) for a, r in zip(self.q[n][:self.N], rest[n])) < 1e-6 and (grip_max is None or self.q[n][self.N] <= grip_max + 1e-9):
                said[n] = "at rest"
        return all(s == "at rest" for s in said.values()), said

    # --- checks ---------------------------------------------------------------------------------------------
    def _into_the_table(self, n: str, q6: Sequence[float]) -> float:
        """How far (m) this arm's fingertips would press into the table with the joints q6, if that is further than
        they do now; else 0."""
        what = f"{n} fingertip pressing into the table"
        new = self.pair.clearance_problems({m: (list(q6) + self.q[m][self.N:] if m == n else self.q[m]) for m in self.arms})
        if what not in new or new[what] >= 0:
            return 0.0
        now = self.pair.clearance_problems(self.q)
        return 0.0 if what in now and new[what] >= now[what] - 1e-4 else -new[what]

    def _keep_clear(self, proposal: dict, reports: dict) -> None:
        """Moves that would bring parts closer than allowed (and closer than now) are not made."""
        now = self.pair.clearance_problems(self.q)
        moving = [n for n in self.arms if proposal[n][:self.N] != self.q[n][:self.N]]

        def worse(q_by_name: Mapping[str, Sequence[float]], slack: float = 1e-4) -> list[str]:
            new = self.pair.clearance_problems(q_by_name)
            return [f"{what} {d * 1000:.0f} mm" for what, d in new.items() if what not in now or d < now[what] - slack]

        for n in moving:  # each arm's own move, against the other arm where it is
            bad = worse({m: (proposal[m] if m == n else self.q[m]) for m in self.arms})
            if bad and not self._slide_past(n, proposal, reports, bad, worse):
                self._hold(n, reports, "too close: " + "; ".join(bad))
        if len([n for n in moving if reports[n].state != "held"]) > 1:
            bad = worse({m: (reports[m].q) for m in self.arms})
            if bad:  # each move alone is fine, both together are not: one arm moves, the other waits this step
                self._hold(moving[-1], reports, "too close: " + "; ".join(bad))

    def _slide_past(self, n: str, proposal: dict, reports: dict, bad: list[str], worse: Any) -> bool:
        """A move that brings this arm closer to the other arm than allowed used to be refused whole, so both arms
        stood still whenever the two grippers worked within 1 cm of each other (13 s of a 5 min session, 2026-11-25).
        Now the same move is tried without its part TOWARD the other arm (first with the hand's angle, then with
        the angle the gripper has): the arm goes on along and away, and only the approach is not made. What is
        commanded is checked like any other move. True: such a move was found and is proposed."""
        r = reports[n]
        others = [m for m in self.arms if m != n]
        if r.state != "following" or r.target is None or len(others) != 1 or not all(others[0] in b for b in bad):
            return False
        q6 = self.q[n][:self.N]
        tool, there = self.pair.fk(n, q6), self.pair.fk(others[0], self.q[others[0]][:self.N])
        # Away from the other arm: the direction between the parts that are too close, where the arm layer can say it
        # (yam_sim: from its clearance model). The line between the two grasp points is a poor stand-in: sliding
        # "along" it carried the arm 4 cm sideways past the hand in a test.
        said = getattr(self.pair, "approach_direction", None)
        u = said({m: (proposal[m] if m == n else self.q[m]) for m in self.arms}, n) if said else None
        if u is None:
            u = [a - b for a, b in zip(tool[0], there[0])]
        size = math.sqrt(sum(x * x for x in u))
        if size < 1e-6:
            return False
        u = [x / size for x in u]
        step = [a - b for a, b in zip(r.target[0], tool[0])]
        toward = min(0.0, sum(a * b for a, b in zip(step, u)))
        along = [a - toward * b for a, b in zip(step, u)]  # the move without its part toward the other arm
        # Turning the gripper, and other parts of the two arms, can still bring them closer with the rest of the
        # move: then it is tried with a small push away from the other
        # arm (2 mm), and last with the angle the gripper has. Nothing that brings any parts closer than allowed AND
        # closer than they are is taken (here without the usual 0.1 mm of slack).
        # One IK solve a try (a step has 20 ms for both arms; five full solves took the slowest steps past 10 ms).
        for push, q_rot in ((0.0, r.target[1]), (0.002, r.target[1]), (0.002, tool[1])):
            p = tuple(t + a + push * b for t, a, b in zip(tool[0], along, u))
            best, js = self._candidates(n, (p, q_rot), q6, give=False)
            e_pos = best[1] if best else 0.0
            if best is None or worse({m: (list(js.q) + proposal[n][self.N:] if m == n else self.q[m]) for m in self.arms}, 1e-6):
                continue
            proposal[n][:self.N] = js.q
            lim = self.limiter[n]
            v_in = min(0.0, sum(a * b for a, b in zip(lim.vel, u)))
            lim.target, lim.vel = (p, q_rot), tuple(v - v_in * b for v, b in zip(lim.vel, u))
            r.q, r.target, r.reach_err_m, r.notes = proposal[n], (p, q_rot), e_pos, r.notes + ["sliding past the other arm"]
            return True
        return False

    def _hold(self, n: str, reports: dict, why: str) -> None:
        r = reports[n]
        r.q[:self.N] = self.q[n][:self.N]
        r.state, r.notes = "held", r.notes + [why]

    def allowed_tracking_error(self, n: str) -> list[float]:
        """Per joint: track_err plus track_lag_s of the fastest commanded speed in the last 0.5 s."""
        h = list(self._recent[n])
        fastest = [max((abs(b[i] - a[i]) for a, b in zip(h, h[1:])), default=0.0) / self.lim.dt for i in range(self.N)]
        return [self.lim.track_err + self.lim.track_lag_s * v for v in fastest]

    def clear_fault(self) -> str:
        """The operator's acknowledgement of a tracking fault: the arms keep holding where they were stopped; the
        hands must be released and pressed again to move them."""
        if not self.fault:
            return ""
        was, self.fault = self.fault, ""
        for n in self.arms:
            self.q[n][:self.N] = list(self.pair.joints(n))[:self.N]
            self._recent[n].clear()
            self._recent[n].append(list(self.q[n][:self.N]))
        return f"fault cleared ({was.split(':')[0]})"

    def _lead_limit(self, n: str, q: list, report: ArmReport) -> None:
        """Every joint of this step's command within joint_lead of where the joint is measured (a command already further
        than that stays where it was, never further). In the simulation the measured joints are the commands: no effect."""
        meas, lead, held = self.pair.joints(n), self.lim.joint_lead, []
        for i in range(self.N):
            last = self.q[n][i]
            lo, hi = min(meas[i] - lead, last), max(meas[i] + lead, last)
            if not lo <= q[i] <= hi:
                q[i] = min(max(q[i], lo), hi)
                held.append(i + 1)
        if held:
            report.notes.append("waiting for joint " + ", ".join(map(str, held)) + " to catch up")

    def _check_tracking(self) -> None:
        for n in self.arms:
            meas = self.pair.joints(n)
            allowed = self.allowed_tracking_error(n)
            for i in range(self.N):
                if abs(meas[i] - self.q[n][i]) > allowed[i]:
                    self.fault = (f"{n} arm joint {i + 1} is {abs(meas[i] - self.q[n][i]):.2f} rad from its command "
                                  f"(allowed {allowed[i]:.2f} at its recent speed): both arms stopped where they are; Enter clears it")
                    for m in self.arms:  # stop where they are
                        self.q[m][:self.N] = list(self.pair.joints(m))[:self.N]
                        self.engaged[m] = False
                    return


def tool_gap(pair: Any, name: str, q6: Sequence[float], target: Any) -> float:
    """Distance from the tool to a target, m (for reports and tests)."""
    return dist(pair.fk(name, q6)[0], target[0])
