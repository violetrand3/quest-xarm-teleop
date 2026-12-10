"""Bimanual NERO: the REAL arms behind the interface yam_control drives. THE ARMS MOVE.

The arms are reached through the lab's own arm helper, RoboCore's python/dev/nero_side.py (started on the lab PC by
`tele.sh check`, its socket ~/shamir-teleop/run/piper.sock), never directly. The helper is the one that talks to the
arms over CAN, and it keeps its own safety under everything this program does:
  - every joint walks to its target at no more than NERO_VMAX (0.35 rad/s, 20 deg/s), the controller's own speed
    is capped (20%), targets are clamped to the joint fences, a target more than 0.5 rad from its command is refused;
  - watchdogs: no joint feedback for 0.25 s, an arm more than 0.25 rad off its command, a controller error, or the
    arm's last link leaving its hard box: the arm stops where it is (motors stay on, holding) with a fault, until an
    operator clears it (`tele.sh clear`);
  - SWITCHING THE MOTORS ON AND OFF IS THE OPERATOR'S, with a person at the arm: `tele.sh on`, `goto ready` before a
    session, `tele.sh park` after it. This program never switches a motor on or off: when it ends, or the link to it
    is lost, the arms hold where they are (the motors stay on: the NERO's joints do not hold without power).

This program: engages both arms (the helper then follows its targets), sends both arms' joint targets and gripper
openings every control step, and reads both arms' joints back for the tracking check. The kinematics and the
clearance model are nero_sim's (RoboCore's compiled cell of the lab).
One client at a time: RoboCore's stack (its `dev` engages the same helper) must not run during a session, nor a second
helper on the same arms.
"""

from __future__ import annotations

import json
import math
import os
import socket
import threading
import time
from pathlib import Path
from typing import Sequence

from nero_sim import N_ARM, SimNeroPair
from yam_setup import ArmSetup, Limits

STROKE = 0.10  # m, the AgileX gripper's full opening (RoboCore's assets/tool/nero_gripper/tool.json)
STATE_MAX_AGE = 0.005  # s: joints read this recently are used again (one read serves both arms in a control step)
GRIP_RESEND_S = 0.5  # an unchanged gripper opening is sent again this often (sent at once when it changes)


class HelperError(RuntimeError):
    pass


class HelperLink:
    """One connection to the arm helper's socket: a JSON request per line, a JSON reply per line."""

    def __init__(self, path: str, timeout: float = 1.0):
        self.path = os.path.expanduser(path)
        if not os.path.exists(self.path):
            raise HelperError(f"the lab's arm helper is not running ({self.path} does not exist): `tele.sh check` on the lab PC first")
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.s.settimeout(timeout)
        self.s.connect(self.path)
        self.buf = b""
        self.lock = threading.Lock()  # the control step and the status loop share the connection: one request at a time

    def ask(self, req: dict) -> dict:
        with self.lock:
            self.s.sendall((json.dumps(req) + "\n").encode())
            while b"\n" not in self.buf:
                chunk = self.s.recv(65536)
                if not chunk:
                    raise HelperError("the arm helper closed the connection")
                self.buf += chunk
            line, self.buf = self.buf.split(b"\n", 1)
        return json.loads(line.decode())

    def close(self) -> None:
        try:
            self.s.close()
        except OSError:
            pass


def _argv(pid: str) -> list[str]:
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes().decode(errors="replace").split("\0")
    except OSError:
        return []


def _is_helper(argv: list[str]) -> bool:
    """A process running the NERO helper's server (its script, then `serve`): not a shell whose command text names it."""
    return any(a.endswith("nero_side.py") and i + 1 < len(argv) and argv[i + 1] == "serve" for i, a in enumerate(argv))


def helper_vmax() -> float | None:
    """The running NERO helper's joint speed cap (its NERO_VMAX, rad/s; 0.35 when not set), from its environment; None
    when no helper of this account runs."""
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            if not _is_helper(_argv(d)):
                continue
            env = dict(x.split("=", 1) for x in Path(f"/proc/{d}/environ").read_bytes().decode(errors="replace").split("\0") if "=" in x)
        except OSError:
            continue
        return float(env.get("NERO_VMAX", "0.35"))
    return None


def other_clients() -> list[str]:
    """Programs on this PC that would command the same arms: RoboCore stacks (their `dev` drives the helper) and
    more than one NERO helper."""
    found, helpers = [], []
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        argv = _argv(d)
        if not argv:
            continue
        args = " ".join(argv)
        exe = argv[0]
        if (exe.endswith("/release/sup") and "--stack" in argv) or exe.endswith("/release/dev"):
            found.append(f"pid {d}: {args[:120]}")
        elif _is_helper(argv):
            helpers.append(f"pid {d}: {args[:120]}")
    if len(helpers) > 1:
        found += [f"a second NERO helper: {h}" for h in helpers]
    return found


BRINGUP_SPEED = 0.35  # rad/s per joint, bringing an arm to ready at the start (tele.sh goto's speed with the helper's default cap)
AT_READY = math.radians(1.0)  # an arm this close to ready on every joint is there (as tele.sh goto)
# The walk to ready never runs further than this ahead of the measured joints, and starts this long after an arm was
# switched on: on 2026-12-07 a left arm just switched on followed nothing for about 0.7 s, the walk ran on, every joint
# was 14.6 deg behind and the helper (14.3) stopped it (it then went on to its last command and held there)
BRINGUP_LEAD = 0.10  # rad
SETTLE_S = 1.0
STILL_S = 3.0  # s: an arm whose joints have not moved 0.5 deg in this long while its goal leads is not following


def bring_up(sock, ready: Sequence[float], names: Sequence[str] = ("left", "right"), speed: float = BRINGUP_SPEED,
             log=print, timeout_s: float = 60.0, lead: float = BRINGUP_LEAD, settle_s: float = SETTLE_S) -> str:
    """The start of a real session (scripts/teleop nero-try/nero-record, after the operator's go): switch on each arm
    that is off, then bring the arms to `ready` one after the other, as `tele.sh on` and `tele.sh goto <arm> ready` do:
    every joint walks straight to its ready angle at `speed` (the helper's own goto walks the same way, each joint at its
    cap until it is there: the same path, slower than the helper's cap when that was raised for speed 15). The helper
    keeps its fences, box and watchdogs. The walk waits for the arm: no joint's goal runs more than `lead` ahead of where
    it is measured (the helper stops an arm 0.25 rad behind), and an arm just switched on is left `settle_s` first.
    Returns why not, or '' when both arms are on, at ready and free of faults; on a failure every arm is told to hold
    where it is. `sock`: the helper's socket path, or a connection (tests)."""
    link = HelperLink(sock, timeout=8.0) if isinstance(sock, str) else sock  # switching on waits up to 5 s in the helper

    def hold_all() -> None:
        for n in names:
            try:
                link.ask({"op": "hold", "role": n})
            except (OSError, HelperError, ValueError):
                pass

    try:
        arms = link.ask({"op": "state"}).get("arms") or {}
        for n in names:
            a = arms.get(n)
            if a is None:
                return f"the helper has no {n} arm"
            if a.get("phase") == "nocan":
                return f"the {n} arm does not report (no CAN feedback): look at its power and cable"
            if a.get("fault"):
                return f"the {n} arm has a fault ({a['fault']}): look at it, then tele.sh clear {n}"
        switched_on = False
        for n in names:
            if arms[n].get("phase") != "running":
                log(f"switching the {n} arm on ...")
                r = link.ask({"op": "on", "role": n})
                if r.get("error"):
                    return f"switching the {n} arm on: {r['error']}"
                switched_on = True
        if switched_on:
            time.sleep(settle_s)
        target = [float(v) for v in ready]
        for n in names:
            st = link.ask({"op": "state", "role": n})
            goal = [float(v) for v in st["q"]]
            far = max(abs(g - t) for g, t in zip(goal, target))
            if far < AT_READY:
                log(f"the {n} arm is at ready")
                continue
            log(f"bringing the {n} arm to ready ({math.degrees(far):.0f} deg on its furthest joint, {math.degrees(speed):.0f} deg/s) ...")
            t0 = last = said = time.monotonic()
            start_q, moved = list(st["q"]), 0.0
            while True:
                time.sleep(0.05)
                now = time.monotonic()
                step, last = speed * (now - last), now
                meas = st["q"]
                # toward ready at `speed`, never more than `lead` ahead of the measured joint (a goal already further
                # stays where it is, never goes further)
                goal = [min(max(g + min(max(t - g, -step), step), min(m - lead, g)), max(m + lead, g))
                        for g, t, m in zip(goal, target, meas)]
                r = link.ask({"op": "goto", "role": n, "q": goal})
                if r.get("error"):
                    hold_all()
                    return f"the {n} arm: {r['error']}"
                st = link.ask({"op": "state", "role": n})
                if st.get("fault") or st.get("phase") != "running":
                    hold_all()
                    return f"the {n} arm stopped on its way to ready: {st.get('fault') or 'phase ' + str(st.get('phase'))}"
                off = max(abs(q - t) for q, t in zip(st["q"], target))
                if off < AT_READY:
                    log(f"the {n} arm is at ready")
                    break
                moved = max(moved, max(abs(q - q0) for q, q0 in zip(st["q"], start_q)))
                behind = max(abs(g - q) for g, q in zip(goal, st["q"]))
                if now - said >= 1.0:
                    said = now
                    log(f"  {n}: {math.degrees(off):.0f} deg to go, {math.degrees(behind):.1f} deg behind its goal")
                if moved < math.radians(0.5) and now - t0 > STILL_S:
                    hold_all()
                    return (f"the {n} arm does not follow its commands (it moved {math.degrees(moved):.1f} deg in {STILL_S:g} s): "
                            f"it holds where it is; look at it")
                if now - t0 > timeout_s:
                    hold_all()
                    return f"the {n} arm is not at ready after {timeout_s:g} s ({math.degrees(off):.0f} deg off): it holds there"
        return ""
    except (OSError, HelperError, ValueError, KeyError) as e:
        hold_all()
        return f"the arm helper: {type(e).__name__}: {e}"
    finally:
        link.close()


class RealNeroPair(SimNeroPair):
    sim = False

    def __init__(self, arms: Sequence[ArmSetup], lim: Limits, cell: Path, helper_sock: str, log=print):
        super().__init__(arms, lim, cell)
        self.log = log
        busy = other_clients()
        if busy:
            raise HelperError("another program would command the arms; nothing was engaged:\n  " + "\n  ".join(busy))
        vmax = helper_vmax()
        if vmax is not None and lim.joint_speed > vmax + 1e-6:
            raise HelperError(f"this speed level moves joints at up to {lim.joint_speed:g} rad/s, but the lab's helper walks them at "
                              f"{vmax:g} rad/s at most (its NERO_VMAX): the arms would fall behind and stop. Park the arms, "
                              f"`tele.sh stop`, then start the helper faster (NERO_VMAX=0.7 NERO_SPEED_PCT=50 tele.sh check), or "
                              f"choose a slower level")
        self.link = HelperLink(helper_sock)
        st = self._read(fresh=True)
        bad = [f"{n}: phase {a.get('phase')}{' (' + a['fault'] + ')' if a.get('fault') else ''}" for n, a in st.items() if a.get("phase") != "running"]
        if bad:
            self.link.close()
            raise HelperError("both arms must be switched on and free of faults (`tele.sh on left|right`, then `goto ... ready`, "
                              "with a person at the arms): " + "; ".join(bad))
        e = self.engage_all()
        if e:
            self.link.close()
            raise HelperError(e)
        self._grip_sent: dict[str, tuple[float, float]] = {}
        self._said: dict[str, float] = {}
        q = {n: [round(v, 3) for v in self.state[n][:N_ARM]] for n in self.names}
        self.log(f"NERO arms engaged through the helper ({self.link.path}); joints now {q}")

    # --- the helper ----------------------------------------------------------------------------------------
    def _read(self, fresh: bool = False) -> dict:
        now = time.monotonic()
        if fresh or now - getattr(self, "_t_state", 0.0) > STATE_MAX_AGE:
            rep = self.link.ask({"op": "state"})
            arms = rep.get("arms")
            if not isinstance(arms, dict) or any(n not in arms for n in self.names):
                raise HelperError(f"the arm helper's state names other arms: {list((arms or {}).keys())}")
            self._arms, self._t_state = arms, now
            for n in self.names:
                a = arms[n]
                w = a.get("width")
                g = min(max(w / STROKE, 0.0), 1.0) if isinstance(w, (int, float)) else (self.state[n][N_ARM] if len(self.state.get(n, [])) > N_ARM else 0.0)
                self.state[n] = [float(v) for v in a["q"][:N_ARM]] + [g]
        return self._arms

    def _say(self, key: str, text: str) -> None:
        """A helper's refusal, printed at most once every 2 s per kind (the control step runs 50 times a second)."""
        now = time.monotonic()
        if now - self._said.get(key, 0.0) > 2.0:
            self._said[key] = now
            self.log(f"arm helper: {text}")

    def engage_all(self) -> str:
        """Both arms follow this program's targets from where they are (again after the operator cleared a fault and
        switched the arm on). Returns why not, or ''."""
        for n in self.names:
            r = self.link.ask({"op": "engage", "role": n})
            if r.get("error"):
                return f"engaging the {n} arm: {r['error']}"
        self._read(fresh=True)
        return ""

    def park_all(self) -> str:
        """Both arms into their rest poses by the lab's helper (its `park`, as `tele.sh park`: at its own slow parking
        speed, then motors off). Returns why not, or ''. The helper stops following this program's targets."""
        errs = []
        self._park_goal: dict[str, list[float]] = {}
        for n in self.names:
            r = self.link.ask({"op": "park", "role": n})
            if r.get("error"):
                errs.append(f"{n} arm: {r['error']}")
            else:
                self._park_goal[n] = list(r.get("goal") or [])
        return "; ".join(errs)

    def park_progress(self) -> dict[str, str]:
        """{arm: 'parked, motors off' | 'fault: <why>' | 'folding into rest, <deg> to go'} from the helper, now."""
        out = {}
        for n, a in self._read(fresh=True).items():
            if n not in self.names:
                continue
            if a.get("fault"):
                out[n] = f"fault: {a['fault']}"
            elif not a.get("motion"):
                out[n] = "parked, motors off"
            else:
                goal = getattr(self, "_park_goal", {}).get(n) or []
                togo = max((abs(q - g) for q, g in zip(a.get("q", []), goal)), default=None)
                out[n] = "folding into rest" + (f", {math.degrees(togo):.0f} deg to go" if togo is not None else "")
        return out

    def helper_faults(self, need_engaged: bool = True) -> dict[str, str]:
        """{arm: why} for every arm the helper has stopped (its watchdogs), or that is no longer engaged.
        `need_engaged=False` (the operator's Enter): an arm that is on and free of faults but not engaged is not a
        reason, engage_all takes it back. After the arm's own collision stop the motors are off; `tele.sh on` then
        leaves it on and not engaged, and until 2026-12-10 Enter was refused for that for ever."""
        out = {}
        for n, a in self._read(fresh=not need_engaged).items():
            if n in self.names and (a.get("phase") != "running" or a.get("fault") or (need_engaged and not a.get("engaged"))):
                out[n] = a.get("fault") or f"phase {a.get('phase')}, {'engaged' if a.get('engaged') else 'not engaged'}"
        return out

    # --- the interface yam_control uses ----------------------------------------------------------------------
    def joints(self, name: str) -> list[float]:
        self._read()
        return list(self.state[name])

    def command(self, name: str, q: Sequence[float]) -> None:
        r = self.link.ask({"op": "target", "role": name, "q": [float(v) for v in q[:N_ARM]]})
        if r.get("error"):
            self._say(f"{name}/target", r["error"])
        if len(q) > N_ARM:
            w = round(min(max(float(q[N_ARM]), 0.0), 1.0) * STROKE, 4)
            last = self._grip_sent.get(name)
            now = time.monotonic()
            if last is None or abs(last[0] - w) > 1e-4 or now - last[1] > GRIP_RESEND_S:
                r = self.link.ask({"op": "grip", "role": name, "width": w})
                if r.get("error"):
                    self._say(f"{name}/grip", r["error"])
                self._grip_sent[name] = (w, now)

    def place(self, name: str, q: Sequence[float]) -> None:
        raise RuntimeError("the real arms are not placed: they start where the operator left them")

    def close(self) -> None:
        """Both arms hold where they are (the helper keeps their motors on); the connection ends."""
        for n in self.names:
            try:
                self.link.ask({"op": "hold", "role": n})
            except (OSError, HelperError, ValueError):
                pass
        self.link.close()
