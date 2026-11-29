#!/usr/bin/env python3
"""YAM arms: a health check of every motor. WITH --arms real THE ARMS ARE SWITCHED ON AND MOVE A LITTLE.

Why: on 2026-11-28 smoke came from the right arm while its joints were moved by hand. A motor that was overheated can
still follow its commands and fail later; what shows damage is what the motors themselves report and we did not look
at: their temperature (driver and rotor), the torque they need (from their current), and their error code.

Runs in I2RT's environment on the lab host (/home/dev/yam/i2rt/.venv/bin/python), like yam_live.py, and holds the same
lock, so no session can run at the same time.

  1. hold: both arms are switched on where they lie and held still for --hold-s. Every motor's error code, temperatures
     and torque are read 10 times a second. Nothing is asked to move.
  2. joints (not with --hold-only): one joint at a time, of one arm at a time: --wiggle rad toward the middle of its
     range at --rate rad/s, a pause, and back. The gripper: 15% of its stroke and back. Each step is checked like a
     session's lowering to rest: no part may come closer than allowed to the table or the other arm.
  3. the arms are taken back to where they lay and switched off.

It stops by itself, goes back and switches off when a motor reports an error, gets hotter than --max-temp, heats up by
more than --max-rise during the check, needs more torque than --max-torque, or trails its command by more than
--max-lag. Ctrl-C does the same.

The result: a table per motor, the same joint of the two arms side by side, and a JSON file (--out).
"""

from __future__ import annotations

import argparse
import json
import signal
import statistics
import sys
import time
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))

from yam_control import ArmReport, BimanualControl  # noqa: E402
from yam_setup import ARMS, limits_at  # noqa: E402

DT = 0.02
NAMES = ["joint 1", "joint 2", "joint 3", "joint 4", "joint 5", "joint 6", "gripper"]


class Stop(Exception):
    pass


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--arms", choices=("sim", "real"), default="sim")
    ap.add_argument("--moves-real-arms", action="store_true", help="with --arms real: the operator knows the arms are switched on and move")
    ap.add_argument("--human-confirmation", default="", help="with --arms real: who decided this, in their words")
    ap.add_argument("--hold-s", type=float, default=30.0)
    ap.add_argument("--hold-only", action="store_true", help="step 1 only: nothing is asked to move")
    ap.add_argument("--only", choices=("left", "right"), help="step 2 for this arm only")
    ap.add_argument("--wiggle", type=float, default=0.12, help="rad each arm joint is moved")
    ap.add_argument("--rate", type=float, default=0.15, help="rad/s")
    ap.add_argument("--max-temp", type=float, default=65.0, help="deg C")
    ap.add_argument("--max-rise", type=float, default=12.0, help="deg C during the check (holding at rest alone warms joint 3 by about 3 deg C in 20 s)")
    ap.add_argument("--max-torque", type=float, default=14.0, help="N.m as the motor reports it (healthy on 2026-11-28: joint 3 holds 7.2 at rest and peaks at 11 when moved)")
    ap.add_argument("--max-lag", type=float, default=0.12, help="rad between a joint and its command")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    real = a.arms == "real"
    if real and not (a.moves_real_arms and a.human_confirmation.strip()):
        print("error: --arms real needs --moves-real-arms and --human-confirmation; nothing was opened", file=sys.stderr)
        return 2
    if not (0.02 <= a.wiggle <= 0.3 and 0.05 <= a.rate <= 0.4 and 5 <= a.hold_s <= 300):
        print("error: --wiggle 0.02..0.3 rad, --rate 0.05..0.4 rad/s, --hold-s 5..300", file=sys.stderr)
        return 2

    lim = limits_at(7.5)
    lock = None
    if real:
        from yam_live import ARMS_LOCK, take_arms_lock
        from yam_real import HARDWARE_FILE, GripperStartError, HardwareFileError, RealYamPair

        lock = take_arms_lock()
        if lock is None:
            print(f"error: another program has the real YAM arms open ({ARMS_LOCK}); nothing was opened", file=sys.stderr)
            return 2
        try:
            pair = RealYamPair(ARMS, lim, HARDWARE_FILE)
        except (HardwareFileError, GripperStartError) as e:
            print(f"error: {e}. Both arms were switched off again.", file=sys.stderr)
            return 2
        print(f"YAM REAL ARMS: both switched on and holding where they lie. Decided by: {a.human_confirmation.strip()[:300]}", flush=True)
    else:
        from yam_sim import SimYamPair

        pair = SimYamPair(ARMS, lim)
        print("YAM SIMULATION (no hardware): the motors' own reports are made up", flush=True)

    control = BimanualControl(pair, ARMS, lim)  # for its clearance check and its record of what is commanded
    arms = list(pair.names)
    start = {n: list(control.q[n]) for n in arms}
    stopping = [""]
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stopping.__setitem__(0, stopping[0] or "stopped by the operator"))

    def motors(n: str) -> list[dict[str, Any]]:
        """What each of the arm's 7 motors reports now."""
        if not real:
            return [{"err": "0x1", "torque": 0.0, "mos": 30.0, "rotor": 30.0} for _ in range(7)]
        return [{"err": str(m.error_code), "torque": float(m.eff), "mos": float(m.temp_mos), "rotor": float(m.temp_rotor)}
                for m in pair.robots[n].motor_chain.read_states()]  # fmt: skip

    first = {n: motors(n) for n in arms}
    seen: dict[str, list[dict[str, Any]]] = {n: [{"err": set(), "mos": [], "rotor": [], "hold_torque": [], "move_torque": [], "lag": []}
                                                 for _ in range(7)] for n in arms}  # fmt: skip
    ticks = [0]

    def step(phase: str, moving: tuple[str, int] | None = None) -> None:
        """One 20 ms step: every arm gets its command again, the motors are read, the limits are checked."""
        for n in arms:
            pair.command(n, control.q[n])
        time.sleep(DT)
        ticks[0] += 1
        if stopping[0]:
            raise Stop(stopping[0])
        if ticks[0] % 5:
            return
        for n in arms:
            meas = pair.joints(n)
            for j, m in enumerate(motors(n)):
                s = seen[n][j]
                s["err"].add(m["err"])
                s["mos"].append(m["mos"])
                s["rotor"].append(m["rotor"])
                lag = abs(meas[j] - control.q[n][j])
                is_moving = moving == (n, j)
                (s["move_torque"] if is_moving else s["hold_torque"]).append(m["torque"])
                if is_moving:
                    s["lag"].append(lag)
                why = ""
                if m["err"].lower() not in ("0x1", "1"):
                    why = f"reports the error code {m['err']}"
                elif max(m["mos"], m["rotor"]) > a.max_temp:
                    why = f"is at {max(m['mos'], m['rotor']):.0f} deg C (limit {a.max_temp:g})"
                elif max(m["mos"] - first[n][j]["mos"], m["rotor"] - first[n][j]["rotor"]) > a.max_rise:
                    why = f"heated up by {max(m['mos'] - first[n][j]['mos'], m['rotor'] - first[n][j]['rotor']):.0f} deg C during the check"
                elif abs(m["torque"]) > a.max_torque:
                    why = f"needs {abs(m['torque']):.1f} N.m (limit {a.max_torque:g})"
                elif j < 6 and lag > a.max_lag:
                    why = f"is {lag:.2f} rad from its command (limit {a.max_lag:g})"
                if why:
                    raise Stop(f"{n} arm {NAMES[j]} {why}, during: {phase}")

    def go(n: str, j: int, target: float, phase: str) -> bool:
        """Joint j of arm n to `target` at the rate, each step under the clearance check. False: a step was refused."""
        per_step = (lim.grip_speed * 0.25 if j == 6 else a.rate) * DT
        while abs(control.q[n][j] - target) > 1e-9:
            d = target - control.q[n][j]
            proposal = {m: list(control.q[m]) for m in arms}
            proposal[n][j] += max(-per_step, min(per_step, d))
            reports = {m: ArmReport("parking", list(proposal[m])) for m in arms}
            control._keep_clear(proposal, reports)
            if reports[n].state == "held":
                print(f"   {n} {NAMES[j]}: not moved further ({'; '.join(reports[n].notes)[:120]})", flush=True)
                return False
            control.q[n] = list(reports[n].q)
            step(phase, (n, j))
        return True

    def pause(seconds: float, phase: str, moving: tuple[str, int] | None = None) -> None:
        for _ in range(int(seconds / DT)):
            step(phase, moving)

    ended, moved = "finished", []
    try:
        print(f"1. holding still for {a.hold_s:g} s ...", flush=True)
        pause(a.hold_s, "holding still")
        if not a.hold_only:
            print("2. one joint at a time ...", flush=True)
            for n in ([a.only] if a.only else arms):
                ranges = pair.joint_ranges(n)
                for j in range(7):
                    q0 = control.q[n][j]
                    if j < 6:
                        lo, hi = ranges[j]
                        target = q0 + (a.wiggle if (lo + hi) / 2 >= q0 else -a.wiggle)
                        target = min(max(target, lo + lim.joint_margin), hi - lim.joint_margin)
                    else:
                        target = q0 + (0.15 if q0 < 0.5 else -0.15)
                    phase = f"moving the {n} arm's {NAMES[j]}"
                    print(f"   {n} {NAMES[j]}: {q0:+.3f} -> {target:+.3f} and back", flush=True)
                    ok = go(n, j, target, phase)
                    pause(1.0, phase, (n, j))
                    go(n, j, q0, phase)
                    pause(0.6, phase)
                    moved.append((n, j, ok))
    except Stop as e:
        ended = str(e)
        print(f"STOPPED: {ended}", flush=True)
    finally:
        try:  # back to where the arms lay, slowly, whatever happened
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            for _ in range(int(20 / DT)):
                far = 0.0
                for n in arms:
                    for j in range(7):
                        d = start[n][j] - control.q[n][j]
                        per = (lim.grip_speed * 0.25 if j == 6 else a.rate) * DT
                        control.q[n][j] += max(-per, min(per, d))
                        far = max(far, abs(d))
                    pair.command(n, control.q[n])
                time.sleep(DT)
                if far < 1e-6:
                    break
            time.sleep(0.5)
        finally:
            last = {n: motors(n) for n in arms}
            pair.close()
            print("Both arms are switched off." if real else "Simulation closed.", flush=True)

    # --- the report ------------------------------------------------------------------------------------------
    med = lambda v: statistics.median(v) if v else None  # noqa: E731
    peak = lambda v: max((abs(x) for x in v), default=None)  # noqa: E731
    f = lambda x, w=6, p=2: " " * (w - 1) + "-" if x is None else f"{x:{w}.{p}f}"  # noqa: E731
    table: dict[str, Any] = {"ended": ended, "arms": {}}
    print(f"\nRESULT: {ended}")
    print("motor            | error codes | driver temp C first > last (max) | rotor temp C first > last (max) | torque N.m holding | moving (peak) | lag rad (max)")
    for j in range(7):
        for n in arms:
            s = seen[n][j]
            row = {"errors": sorted(s["err"]), "mos_first": first[n][j]["mos"], "mos_last": last[n][j]["mos"], "mos_max": max(s["mos"], default=None),
                   "rotor_first": first[n][j]["rotor"], "rotor_last": last[n][j]["rotor"], "rotor_max": max(s["rotor"], default=None),
                   "hold_torque_median": med(s["hold_torque"]), "hold_torque_peak": peak(s["hold_torque"]),
                   "move_torque_peak": peak(s["move_torque"]), "lag_max": max(s["lag"], default=None)}  # fmt: skip
            table["arms"].setdefault(n, {})[NAMES[j]] = row
            print(f"{n:5s} {NAMES[j]:9s} | {','.join(row['errors']) or '-':11s} | {f(row['mos_first'], 5, 0)} > {f(row['mos_last'], 5, 0)} ({f(row['mos_max'], 5, 0)})"
                  f"            | {f(row['rotor_first'], 5, 0)} > {f(row['rotor_last'], 5, 0)} ({f(row['rotor_max'], 5, 0)})"
                  f"           | {f(row['hold_torque_median'])} (peak {f(row['hold_torque_peak'])}) | {f(row['move_torque_peak'])}      | {f(row['lag_max'], 6, 3)}")  # fmt: skip
    if a.out:
        a.out.write_text(json.dumps(table, indent=1))
    return 0 if ended == "finished" else 3


if __name__ == "__main__":
    sys.exit(main())
