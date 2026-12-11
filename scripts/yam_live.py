#!/usr/bin/env python3
"""Bimanual YAM teleop on the lab host: the Quest controllers drive two YAM arms, SIMULATED (--arms sim, the
default: no hardware) or REAL (--arms real: THE ARMS MOVE; needs --moves-real-arms and the operator's typed
confirmation, and the bring-up's hardware file, see yam_real.py). Started by scripts/teleop yam-sim / yam-try.

--robot nero: the same teleop on the Nine Scale lab's two AgileX NERO arms (7 joints each; docs/nero_teleop.md):
nero_setup.py and nero_sim.py in place of yam_setup.py and yam_sim.py, the model from RoboCore's compiled cell of
the lab (--cell). Started by scripts/teleop nero-sim / nero-try / nero-record. The real NERO arms (--arms real) are
reached through the lab's arm helper (nero_real.py, --helper-sock): it switches nothing on or off, and when this
program ends the arms hold where they are (the operator parks them with the lab's tele.sh).

Runs in I2RT's environment (/home/dev/yam/i2rt/.venv/bin/python). Receives the Quest stream (protocol v2, the
xArm teleop's sender, loopback only, through the operator's SSH tunnel), runs the bimanual teleop step (yam_teleop)
at 50 Hz, and shows the arms in a browser page (viser, loopback only, through a second tunnel). Each hand: hold the
side grip (middle finger) to move its arm, release to stop; the index trigger closes that arm's gripper.

Ending: SIGINT/SIGTERM (Ctrl-C or scripts/teleop stop on the operator's PC), the time limit, no connection from the
operator's PC for --link-lost-exit-s, or a failure of the control step. Every one of them first LOWERS BOTH ARMS TO
THEIR REST POSES at --park-speed, under the same clearance rules as teleop, and only then lets the arms go (real
arms: torque off, they go limp, so they must be at rest first). If lowering cannot finish within --park-timeout-s
the arms stay held where they are and the program says so; a second SIGINT then ends it (real arms go limp).
Saved routes (--routes-dir, arm_routes.py; docs/nero_routes.md): each hand's thumbstick sends its arm along a route
saved before from home to a named spot and back, and records new ones; when the session ends, an arm at a spot first
goes home along its route, then the lowering starts. --go ARM:WHERE (scripts/teleop nero-go, no headset): one arm goes
along its saved route to a spot, or home, and the program ends with both arms holding where they are (no lowering);
Ctrl-C stops the move where the arm is.
SIGUSR1 (Enter in the operator's terminal), or X and Y held together on the left controller for 1.5 s
(yam_teleop.ControllerAck), acknowledges latched hand problems (e.g. a headset reference change) and a
stopped-arms fault: the arms keep holding; a hand is released and pressed again to move its arm.
Console: one status line every 0.5 s; "ENDING: <why>" when it ends by itself; a JSON result line last.
"""

from __future__ import annotations

import argparse
import dataclasses
import fcntl
import json
import math
import os
import re
import signal
import sys
import threading
import time
import traceback
from pathlib import Path
from typing import Any

import quest_pose_transport as pt
from quest_pose_stream_receiver import log_fields
from quest_stream_receiver import DiagnosticServer
from teleop_input import ChannelReceiverState
from yam_control import BimanualControl
from yam_input import BimanualChannel
from yam_setup import ARMS, SPEEDS, limits_at
from yam_teleop import ControllerAck, YamTeleop

WORK = [0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0]  # simulation start: elbow bent, gripper forward and open
PORT, VIEW_PORT = 28766, 28767  # loopback on the lab host; not the xArm teleop's 28765, not 8765
REAL_SPEED = 7.5  # cm/s, the real arms' default speed level (yam_setup.SPEEDS); the simulation's is 15
ARMS_LOCK = Path("/tmp/yam_real_arms.lock")  # held while this program has the real arms open (any copy, any session)
NERO_LOCK = Path("/tmp/nero_real_arms.lock")  # the same for the NERO arms
RETURN_TIMEOUT_S = 120.0  # s: the session's end, arms going home along their saved routes (then lowered from where they are)
FOLD_TIMEOUT_S = 90.0  # s, the real NERO arms' fold from ready into rest by the lab's helper (about 15 s at its 10 deg/s)


def take_arms_lock(path: Path = ARMS_LOCK):
    """-> the open lock file (keep it open: closing it, or the program ending in any way, releases it), or None when
    another program holds it. Two programs must never command the same arms."""
    f = path.open("a+")
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        f.close()
        return None
    f.seek(0), f.truncate(), f.write(f"{os.getpid()}\n"), f.flush()
    return f


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", choices=("yam", "nero"), default="yam", help="which arms: the YAMs (default) or the NERO lab's")
    ap.add_argument("--cell", type=Path, help="with --robot nero: RoboCore's compiled cell of the lab (build/cell/<hash>, with its scene.xml)")
    ap.add_argument("--helper-sock", default="~/shamir-teleop/run/piper.sock", help="with --robot nero --arms real: the lab's arm helper's socket")
    ap.add_argument("--arms", choices=("sim", "real"), default="sim")
    ap.add_argument("--moves-real-arms", action="store_true", help="with --arms real: the operator knows the arms will move")
    ap.add_argument("--human-confirmation", default="", help="with --arms real: what the operator typed at the go/no-go questions")
    ap.add_argument("--hardware-file", type=Path, help="with --arms real: the bring-up's measurements (default: yam_real.HARDWARE_FILE)")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--view-port", type=int, default=VIEW_PORT)
    ap.add_argument("--scale", type=float, default=0.667)
    ap.add_argument("--no-velocity-ff", action="store_true", help="real arms: send positions only (as before 2026-11-19)")
    ap.add_argument("--speed", type=float, help=f"speed level, the tool's top speed in cm/s: {', '.join(f'{s:g}' for s in SPEEDS)} "
                    f"(default {REAL_SPEED:g} on the real arms, 15 in the simulation)")  # fmt: skip
    ap.add_argument("--operator-yaw", type=float, default=0.0)
    ap.add_argument("--input-fresh-ms", type=float, default=400.0)
    ap.add_argument("--duration", type=float, default=0.0, help="end after this many seconds (0 = until stopped)")
    ap.add_argument("--link-lost-exit-s", type=float, default=0.0, help="end after this long without the operator's PC (default: 60 sim, 10 real)")
    ap.add_argument("--first-link-s", type=float, default=60.0,
                    help="the operator's PC must first connect within this long of the start (its tunnel and sender start after this "
                         "program; over the NERO's slow link that took more than 10 s, 2026-12-09); after that --link-lost-exit-s counts")
    ap.add_argument("--park-speed", type=float, default=0.3, help="joint speed while lowering to rest, rad/s")
    ap.add_argument("--park-timeout-s", type=float, default=40.0)
    ap.add_argument("--nero-end", choices=("park", "ready"), default="park",
                    help="real NERO arms, once back at ready: park (the lab's helper folds them into rest and switches them off, "
                         "as the YAM ends at rest) or ready (they stay on and hold at ready)")
    ap.add_argument("--record-dir", type=Path, help="record demos here (thumb A starts / saves, B discards); needs --record-cam")
    ap.add_argument("--record-cam", action="append", default=[], help="NAME=http://127.0.0.1:<port>/<path>: a camera saved with every demo")
    ap.add_argument("--record-max-s", type=float, default=300.0, help="a demo still recording after this long is saved and closed")
    ap.add_argument("--record-min-free-gb", type=float, default=6.0)
    ap.add_argument("--routes-dir", type=Path, help="saved routes (arm_routes.py): read from and recorded into this folder; "
                    "each hand's thumbstick works its own arm's routes")
    ap.add_argument("--spots", default="", help="with --routes-dir: the spots' names, comma-separated (NERO_SPOTS)")
    ap.add_argument("--route-speed", type=float, default=0.35, help="rad/s: the fastest joint during a route move (never more than the speed level's)")
    ap.add_argument("--route-tool-speed", type=float, default=0.10, help="m/s: the tool's top speed during a route move")
    ap.add_argument("--go", metavar="ARM:WHERE", help="no headset: ARM (left/right) goes along its saved route to the spot WHERE "
                    "(from home), or WHERE=home back from a spot; then the program ends, both arms holding where they are (needs --routes-dir)")
    ap.add_argument("--log", type=Path, help="every control step (JSON lines)")
    ap.add_argument("--link-log", type=Path, help="the receiver's packet log")
    a = ap.parse_args(argv)
    real = a.arms == "real"
    nero = a.robot == "nero"
    arms_setup, speeds, limits_for = ARMS, SPEEDS, limits_at  # the YAM's, or the NERO's below
    if nero:
        if a.cell is None:
            print("error: --robot nero needs --cell (RoboCore's compiled cell of the lab, build/cell/<hash>)", file=sys.stderr)
            return 2
        from nero_setup import ARMS as arms_setup, READY, REAL_SPEEDS, SPEEDS as speeds, limits_at as limits_for

        if real and a.speed is not None and a.speed not in REAL_SPEEDS:
            print(f"error: --speed {a.speed:g} is not a level for the real NERO arms ({', '.join(f'{s:g}' for s in REAL_SPEEDS)}); nothing was opened", file=sys.stderr)
            return 2
    if not a.link_lost_exit_s:
        a.link_lost_exit_s = 10.0 if real else 60.0
    if not (0.1 <= a.scale <= 1.5 and -180 <= a.operator_yaw <= 180 and 100 <= a.input_fresh_ms <= 500 and a.duration >= 0
            and 0.05 <= a.park_speed <= 0.6 and 5 <= a.park_timeout_s <= 120 and 2 <= a.link_lost_exit_s <= 600
            and 0.05 <= a.route_speed <= 1.2 and 0.02 <= a.route_tool_speed <= 0.30 and 2 <= a.first_link_s <= 600):  # fmt: skip
        print("error: argument outside its allowed range", file=sys.stderr)
        return 2
    go = None
    if a.go:
        arm_, _, where_ = a.go.partition(":")
        if a.routes_dir is None or arm_ not in ("left", "right") or not where_ or a.record_dir:
            print("error: --go needs --routes-dir and ARM:WHERE (left or right, a spot or home); not with --record-dir", file=sys.stderr)
            return 2
        go = (arm_, where_)
    if bool(a.record_dir) != bool(a.record_cam):
        print("error: --record-dir and --record-cam go together", file=sys.stderr)
        return 2
    if real and not (a.moves_real_arms and a.human_confirmation.strip()):
        print("error: --arms real needs --moves-real-arms and --human-confirmation (the operator's answers); nothing was opened", file=sys.stderr)
        return 2
    robot = "NERO" if nero else "YAM"
    banner = f"{robot} REAL ARMS (THE ARMS MOVE)" if real else f"{robot} SIMULATION (no hardware)"

    speed = a.speed if a.speed is not None else (REAL_SPEED if real or nero else 15)
    if speed not in speeds:
        print(f"error: --speed {speed:g} is not a level ({', '.join(f'{s:g}' for s in speeds)}); nothing was opened", file=sys.stderr)
        return 2
    # What the operator confirmed is what runs: a speed level and hand scale named in the confirmation must be these
    # (2026-12-07: a NERO session confirmed at 15 cm/s ran at 7.5, the session script having taken the YAM's speed)
    for what, rx, have in (("speed level", r"speed level ([0-9.]+) cm/s", speed), ("hand scale", r"hand scale ([0-9.]+)", a.scale)):
        m = re.search(rx, a.human_confirmation or "")
        if m and abs(float(m.group(1).rstrip(".")) - have) > 1e-6:
            print(f"error: the operator confirmed {what} {m.group(1).rstrip('.')}, but this program was started with {have:g}; nothing was opened", file=sys.stderr)
            return 2
    lim = limits_for(speed)
    print(f"speed level {speed:g} cm/s: tool {lim.tool_speed:.3f} m/s, {math.degrees(lim.tool_rot_speed):.0f} deg/s, "
          f"joints {lim.joint_speed:g} rad/s, arms kept {lim.clearance * 100:.0f} cm apart; hand scale {a.scale:g}", flush=True)
    if real and nero:
        from nero_real import HelperError, RealNeroPair

        arms_lock = take_arms_lock(NERO_LOCK)  # noqa: F841  held until this program ends
        if arms_lock is None:
            print(f"error: another program has the real NERO arms ({NERO_LOCK} is held, pid {NERO_LOCK.read_text().strip() or '?'}); nothing was engaged", file=sys.stderr)
            return 2
        try:
            pair = RealNeroPair(arms_setup, lim, a.cell, a.helper_sock, log=lambda m: print(m, flush=True))
        except (OSError, ValueError, HelperError) as e:
            print(f"error: {e}", file=sys.stderr)
            return 2
        grip_max = None
        print(f"{banner}: both arms engaged through the lab's helper, holding where they are. Confirmation: {a.human_confirmation.strip()[:300]}", flush=True)
    elif real:
        from yam_real import GRIP_REST_MAX, HARDWARE_FILE, GripperStartError, HardwareFileError, RealYamPair

        arms_lock = take_arms_lock()  # noqa: F841  held until this program ends
        if arms_lock is None:
            print(f"error: another program has the real YAM arms open ({ARMS_LOCK} is held, pid "
                  f"{ARMS_LOCK.read_text().strip() or '?'}); nothing was opened", file=sys.stderr)  # fmt: skip
            return 2

        try:
            pair = RealYamPair(arms_setup, lim, a.hardware_file or HARDWARE_FILE, velocity_ff=not a.no_velocity_ff)
        except HardwareFileError as e:
            print(f"error: {e}; nothing was opened", file=sys.stderr)
            return 2
        except GripperStartError as e:
            print(f"error: {e}. Both arms were switched off again.", file=sys.stderr)
            return 2
        grip_max = GRIP_REST_MAX
        print(f"{banner}: both arms enabled and holding where they are. Confirmation: {a.human_confirmation.strip()[:300]}", flush=True)
    elif nero:
        from nero_sim import SimNeroPair

        try:
            pair = SimNeroPair(arms_setup, lim, a.cell)
        except (OSError, ValueError) as e:
            print(f"error: {e}; nothing was opened", file=sys.stderr)
            return 2
        for n in pair.names:
            pair.place(n, list(READY) + [1.0])
        grip_max = None
    else:
        from yam_sim import SimYamPair

        pair = SimYamPair(arms_setup, lim)
        for n in pair.names:
            pair.place(n, WORK)
        grip_max = None
    rest = {n: pair.rest(n) for n in pair.names}
    control = BimanualControl(pair, arms_setup, lim)
    teleop = YamTeleop(control, a.scale, a.operator_yaw, a.input_fresh_ms)
    channel = BimanualChannel()
    desk = None
    if a.routes_dir is not None:
        from arm_routes import RouteDesk

        desk = RouteDesk(control, a.routes_dir, [x.strip() for x in a.spots.split(",") if x.strip()], rest, a.route_speed,
                         a.route_tool_speed, log=lambda m: print(m, flush=True),
                         meta={"robot": a.robot, "cell": a.cell.name if a.cell else None, "speed_level": speed})  # fmt: skip
        print(f"saved routes ({a.routes_dir}): " + "; ".join(f"{n} arm: {', '.join(sorted(desk.routes[n])) or 'none'}" for n in desk.routes)
              + f". Spots: {', '.join(desk.spots_cfg) or 'none named (NERO_SPOTS)'}. Thumbstick: flick to choose, click to go / come back / stop,"
              f" hold to record", flush=True)  # fmt: skip
    server = DiagnosticServer(ChannelReceiverState(channel), a.port, a.link_log.open("x") if a.link_log else None,
                              decode_fn=pt.decode, proto_version=pt.PROTOCOL_VERSION, log_fields=log_fields)  # fmt: skip
    view = None
    try:
        if go is not None:
            raise RuntimeError("not with --go")
        if nero:
            from nero_sim import SimView
        else:
            from yam_sim import SimView

        view = SimView(pair, a.view_port)
    except Exception as e:  # the view is a convenience; the arms do not depend on it
        print(f"no browser view: {e}", flush=True)
    log = a.log.open("x", encoding="utf-8") if a.log else None
    episodes = None
    if a.record_dir:
        from yam_recorder import YamEpisodeRecorder

        cams = dict(c.split("=", 1) for c in a.record_cam)
        episodes = YamEpisodeRecorder(a.record_dir, {"tool": "yam_live", "robot": a.robot, "arms": a.arms, "args": {k: str(v) for k, v in vars(a).items()},
                                                     "setup": {n: vars(x) for n, x in control.arms.items()}, "limits": vars(lim),
                                                     "rest_q": rest, "human_confirmation": a.human_confirmation},
                                      cams, None, a.record_min_free_gb, a.record_max_s, log=lambda m: print(m, flush=True))  # fmt: skip
    go_state = {"started": False, "result": ""}  # --go: what became of the move
    prev_clutch: dict[str, str] = {}
    prev_fault = [""]
    last_t = [0]

    def record(views: dict, reports: dict, now: int) -> None:
        """One step for the demo recorder (only while teleop runs; never while lowering)."""
        arms = {}
        for h, r in reports.items():
            s = views[h].sample if views.get(h) is not None else None
            meas = pair.joints(h)
            tool = pair.fk(h, meas[:control.N])
            tgt = control.limiter[h].target if control.engaged[h] else None
            arms[h] = {"clutch": r.clutch, "arm": r.arm, "q_cmd": [round(v, 5) for v in control.q[h]], "q_meas": [round(v, 5) for v in meas],
                       "tcp_p": [round(v, 5) for v in tool[0]], "tcp_q": [round(v, 6) for v in tool[1]],
                       "target_p": None if tgt is None else [round(v, 5) for v in tgt[0]], "target_q": None if tgt is None else [round(v, 6) for v in tgt[1]],
                       "grip_cmd": round(control.q[h][control.N], 4), "trig": None if s is None else s.trigger, "squeeze": None if s is None else s.grip,
                       "hand_p": None if s is None or s.p_m is None else [round(v, 5) for v in s.p_m],
                       "hand_q": None if s is None or s.q_xyzw is None else [round(v, 6) for v in s.q_xyzw],
                       "input_age_ms": None if s is None else round((now - s.arrival_ns) / 1e6, 1), "notes": r.notes,
                       "route": None if desk is None else (desk.moving[h] or (f"recording {desk.rec[h]['spot']}" if desk.rec[h] else None))}  # fmt: skip
            if prev_clutch.get(h) != r.clutch:
                episodes.on_record({"k": "transition", "t": now, "arm": h, "old": prev_clutch.get(h), "new": r.clutch})
                prev_clutch[h] = r.clutch
        if control.fault and control.fault != prev_fault[0]:
            episodes.on_record({"k": "fault", "t": now, "reason": control.fault})
        prev_fault[0] = control.fault
        rs = views["right"].sample if views.get("right") is not None else None
        episodes.on_record({"k": "tick", "t": now, "dt_ms": round((now - last_t[0]) / 1e6, 2) if last_t[0] else None, "arms": arms,
                            "btn_a": None if rs is None else rs.a, "btn_b": None if rs is None else rs.b})  # fmt: skip
        last_t[0] = now
    closing, ack = threading.Event(), threading.Event()
    button_ack = ControllerAck()  # X+Y held on the left controller: as Enter
    stops = [0]
    phase = ["teleop"]  # teleop -> (ending -> returning: arms at a saved spot go home along its route) -> parking -> parked, or -> holding
    last: dict[str, Any] = {"reports": None, "connected": False, "steps": 0, "park": {}}
    ended = [""]

    def on_stop(*_: Any) -> None:
        stops[0] += 1

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_stop)
    signal.signal(signal.SIGUSR1, lambda *_: ack.set())
    start = time.monotonic_ns()

    def scheduler() -> None:
        nxt = time.monotonic_ns()
        while not closing.is_set():
            now = time.monotonic_ns()
            try:
                if phase[0] == "teleop" and go is not None:  # no headset: the one move, then done (the arms hold)
                    if not go_state["started"]:
                        go_state["started"] = True
                        why = desk.go_to(go[0], go[1], now)
                        if why:
                            go_state["result"] = why
                    reports = control.tick({})
                    desk.after_step(reports, now)
                    if not go_state["result"] and not desk.moving[go[0]]:
                        go_state["result"] = control.auto_said[go[0]] or "there"
                    last.update(steps=last["steps"] + 1, go={n: (r.state, r.notes) for n, r in reports.items()})
                    if log:
                        log.write(json.dumps({"t": round((now - start) / 1e9, 3), "go": a.go, **{n: {"arm": r.state, "q": [round(v, 4) for v in control.q[n]],
                                              "meas": [round(v, 4) for v in pair.joints(n)] if real else None, "notes": r.notes} for n, r in reports.items()}}) + "\n")  # fmt: skip
                    if go_state["result"]:
                        phase[0] = "done"
                elif phase[0] == "go-stop":  # Ctrl-C during --go: the move stops where the arm is
                    desk.stop(go[0], "Ctrl-C", now)
                    go_state["result"] = go_state["result"] or "stopped (Ctrl-C)"
                    phase[0] = "done"
                elif phase[0] == "teleop":
                    views = channel.hand_views()
                    if button_ack.update(views["left"].sample if views.get("left") is not None else None, now):
                        print("X+Y held on the left controller: acknowledging, as Enter does", flush=True)
                        ack.set()
                    if ack.is_set():
                        ack.clear()
                        hf = pair.helper_faults(need_engaged=False) if real and nero else {}
                        e = "" if hf or not (real and nero) else pair.engage_all()
                        if hf or e:  # the NERO helper still stops an arm: the operator clears it on the lab PC first
                            print("not acknowledged: " + (e or "; ".join(f"{n} arm: {w}" for n, w in hf.items())
                                  + ". Look at the arm, then on the lab PC: tele.sh clear <arm> and tele.sh on <arm>; then Enter again"), flush=True)
                        else:
                            print("acknowledged: " + "; ".join(teleop.acknowledge()), flush=True)
                    if desk is not None:
                        desk.tick(views, now)
                    reports = teleop.tick(views, now)
                    if desk is not None:
                        desk.after_step(reports, now)
                    last.update(reports=reports, connected=views["right"].connected, steps=last["steps"] + 1)
                    if episodes is not None:
                        try:
                            record(views, reports, now)
                        except Exception as e:  # recording must never disturb the arms
                            print(f"recording a step failed: {type(e).__name__}: {e}"[:200], flush=True)
                    if log:  # "q": commanded, "meas": measured (real arms; the simulation reads back its command)
                        log.write(json.dumps({"t": round((now - start) / 1e9, 3), **{h: {"clutch": r.clutch, "arm": r.arm, "grip": r.gripper,
                                              "q": [round(v, 4) for v in control.q[h]], "meas": [round(v, 4) for v in pair.joints(h)] if real else None,
                                              "notes": r.notes} for h, r in reports.items()}}) + "\n")  # fmt: skip
                elif phase[0] == "ending":  # the session ends: a recording is dropped, a move stops; an arm at a spot goes home along its route
                    sent = []
                    if desk is not None:
                        desk.end(now)
                        sent = [] if control.fault else desk.return_home(now)
                    phase[0] = "returning" if sent else "parking"
                elif phase[0] == "returning":
                    reports = control.tick({})
                    desk.after_step(reports, now)
                    last["park"] = {n: (f"{desk.moving[n]} {control.auto[n].progress() * 100:.0f}%" if control.auto[n] is not None else
                                        control.auto_said[n] or "there") for n in pair.names if desk.moving[n] or control.auto_said[n]}  # fmt: skip
                    if log:
                        log.write(json.dumps({"t": round((now - start) / 1e9, 3), "returning": last["park"], "q": control.q}) + "\n")
                    if all(control.auto[n] is None for n in pair.names):
                        phase[0] = "parking"
                elif phase[0] == "parking":
                    done, said = control.park_tick(rest, a.park_speed, grip_max)
                    last["park"] = said
                    if log:
                        log.write(json.dumps({"t": round((now - start) / 1e9, 3), "parking": said, "q": control.q}) + "\n")
                    if done:
                        phase[0] = "parked"
                elif phase[0] in ("folding", "folded"):
                    pass  # the lab's helper has the real NERO arms: its park folds them into rest, then switches them off
                else:  # parked or holding: the arms keep their last command
                    for n in pair.names:
                        pair.command(n, control.q[n])
            except Exception:
                traceback.print_exc()
                if go is not None and phase[0] in ("teleop", "go-stop"):  # --go never lowers: the arms hold where they are
                    go_state["result"] = go_state["result"] or "the control step failed (see the traceback above)"
                    phase[0] = "done"
                elif phase[0] == "teleop":
                    ended[0] = "the control step failed (see the traceback above)"
                    phase[0] = "parking"  # lowering uses only the joint step and the clearance check
                elif phase[0] in ("ending", "returning"):  # lowered from where the arms are
                    phase[0] = "parking"
                else:
                    phase[0] = "holding"
            nxt += int(lim.dt * 1e9)
            delay = (nxt - time.monotonic_ns()) / 1e9
            if delay < 0:
                nxt = time.monotonic_ns()
            else:
                closing.wait(delay)

    def viewer() -> None:
        while view is not None and not closing.wait(1 / 15):
            try:
                view.show({n: list(q) for n, q in control.q.items()},
                          {n: (lm.target if control.engaged[n] else None) for n, lm in control.limiter.items()})
            except Exception:
                traceback.print_exc()
                return

    server.start()
    threads = [threading.Thread(target=scheduler, name="scheduler", daemon=True), threading.Thread(target=viewer, name="viewer", daemon=True)]
    for th in threads:
        th.start()
    print(f"{banner}. Listening on 127.0.0.1:{server.port}; view on 127.0.0.1:{a.view_port}. Left hand -> left arm, right hand -> right arm.", flush=True)
    last_link, park_t0, warned, fold_t0, ret_t0, ever_linked = 0.0, None, 0, 0.0, None, False
    while True:
        closing.wait(0.5)
        t = (time.monotonic_ns() - start) / 1e9
        if last["connected"]:
            last_link, ever_linked = t, True
        # until the operator's PC has connected once, the longer first-link allowance (the arms hold meanwhile)
        link_limit = a.link_lost_exit_s if ever_linked else max(a.link_lost_exit_s, a.first_link_s)
        if phase[0] == "teleop" and real and nero and not control.fault:
            try:  # the lab helper's own watchdogs stopped an arm: both arms stop here too, latched, with its reason
                hf = pair.helper_faults()
            except Exception as e:  # noqa: BLE001
                hf = {"both": f"the arm helper does not answer ({type(e).__name__}: {e})"[:200]}
            if hf:
                control.fault = ("stopped by the lab's arm helper: " + "; ".join(f"{n} arm: {w}" for n, w in hf.items())
                                 + ". Both arms hold. Look at the arm, then on the lab PC tele.sh clear <arm> and tele.sh on <arm>; Enter here continues")
                for n in control.arms:
                    control.engaged[n] = False
        if phase[0] == "teleop" and go is not None:
            if stops[0] or ended[0] or (a.duration and t >= a.duration):
                ended[0] = ended[0] or ("stopped by the operator" if stops[0] else "time limit")
                phase[0] = "go-stop"
            elif desk.moving[go[0]]:
                g = last.get("go", {}).get(go[0])
                w = control.auto[go[0]]
                print(f"{t:7.1f}s {banner} | GO {go[0]} arm: {desk.moving[go[0]]}" + (f" {w.progress() * 100:.0f}%" if w is not None else "")
                      + (f" [{'; '.join(g[1][1:])[:200]}]" if g and len(g[1]) > 1 else ""), flush=True)
        if phase[0] == "done":
            res = go_state["result"]
            print(f"{go[0]} arm, {go[1]}: {res}. Both arms hold where they are" + (" (the lab's helper keeps them on)." if real else "."), flush=True)
            break
        if phase[0] == "teleop":
            why = ("stopped by the operator" if stops[0] else ended[0] or
                   ("time limit" if a.duration and t >= a.duration else
                    (f"no connection from the operator's PC for {a.link_lost_exit_s:g} s" if ever_linked else
                     f"the operator's PC did not connect within {link_limit:g} s of the start") if t - last_link >= link_limit else ""))  # fmt: skip
            if why:
                ended[0] = why
                if episodes is not None:
                    episodes.request("end")  # a demo in progress is saved now: the lowering is not part of it
                phase[0] = "ending" if desk is not None else "parking"
                stops[0] = min(stops[0], 1)
            r = last["reports"]
            if r is not None and phase[0] == "teleop":
                hands = " | ".join(f"{h}: {x.clutch} {x.arm} grip={x.gripper}" + (f" [{'; '.join(x.notes)[:220]}]" if x.notes else "") for h, x in r.items())
                ep = "" if episodes is None else f" | ep={episodes.status()}"
                # the routes before the hands: the headset shows the first 600 characters of this line
                rt = "" if desk is None else f"routes: {desk.status(time.monotonic_ns())} | "
                print(f"{t:7.1f}s {banner} | input={'CONNECTED' if last['connected'] else 'DISCONNECTED'} | {rt}{hands}{ep}", flush=True)
        if phase[0] in ("ending", "returning"):
            if ret_t0 is None:
                ret_t0 = t
                if ended[0] != "stopped by the operator":
                    print(f"ENDING: {ended[0]}", flush=True)
            if phase[0] == "returning":
                print(f"{t:7.1f}s {banner} | RETURNING along the saved routes | " + " | ".join(f"{n}: {s}" for n, s in last["park"].items()), flush=True)
                if stops[0] > 1 and stops[0] != warned:
                    warned = stops[0]
                    print("still going home along the saved route" + ("; for an emergency use the e-stop" if real else ""), flush=True)
                if t - ret_t0 > RETURN_TIMEOUT_S:
                    print(f"not home along the routes after {RETURN_TIMEOUT_S:g} s: lowering from where the arms are", flush=True)
                    phase[0] = "parking"
        if phase[0] == "parking":
            if park_t0 is None:
                park_t0 = t
                if ended[0] != "stopped by the operator" and ret_t0 is None:
                    print(f"ENDING: {ended[0]}", flush=True)
                print("Lowering both arms to rest ...", flush=True)
            print(f"{t:7.1f}s {banner} | LOWERING | " + " | ".join(f"{n}: {s}" for n, s in last["park"].items()), flush=True)
            if stops[0] > 1 and stops[0] != warned:
                warned = stops[0]
                print("still lowering to rest" + ("; for an emergency use the e-stop" if real else ""), flush=True)
            if t - park_t0 > a.park_timeout_s:
                phase[0] = "holding"
        if phase[0] == "parked" and real and nero:
            # the commands reached ready; the real arms must have too (an arm the helper stopped did not follow)
            off = {n: max(abs(m - r) for m, r in zip(pair.joints(n)[:control.N], rest[n])) for n in pair.names}
            if max(off.values()) > 0.05:
                last["park"] = {n: (f"{math.degrees(d):.0f} deg from ready (measured)" if d > 0.05 else "at ready") for n, d in off.items()}
                phase[0] = "holding"
        if phase[0] == "parked" and real and nero and a.nero_end == "park":
            # As the YAM ends at rest: from ready, the lab's helper folds each arm into its rest pose at its own slow
            # parking speed (NERO_PARK_VMAX, 10 deg/s), as `tele.sh park` does, and switches its motors off there.
            e = pair.park_all()
            if e:
                last["park"] = {"helper": f"its park was refused: {e}"}
                phase[0] = "holding"
            else:
                phase[0], fold_t0 = "folding", t
                print("Both arms are at ready; the lab's helper now folds them into rest (slowly) and switches them off ...", flush=True)
        if phase[0] == "folding":
            try:
                prog = pair.park_progress()
            except Exception as e:  # noqa: BLE001
                prog = {"helper": f"does not answer ({type(e).__name__}: {e})"[:200]}
            last["park"] = prog
            print(f"{t:7.1f}s {banner} | LOWERING | " + " | ".join(f"{n}: {s}" for n, s in prog.items()), flush=True)
            if set(prog) == set(pair.names) and all(s == "parked, motors off" for s in prog.values()):
                phase[0] = "folded"
            elif set(prog) != set(pair.names) or any(s.startswith("fault") for s in prog.values()):
                phase[0] = "holding"
            elif t - fold_t0 > FOLD_TIMEOUT_S:
                last["park"] = {**prog, "time": f"not parked after {FOLD_TIMEOUT_S:g} s"}
                phase[0] = "holding"
        if phase[0] == "folded":
            print("Both arms are at rest: parked by the lab's helper, motors off.", flush=True)
            break
        if phase[0] == "parked":
            print("Both arms are at rest.", flush=True)
            break
        if phase[0] == "holding":
            if warned != -1:
                warned = -1
                stops[0] = 1
                print("COULD NOT LOWER BOTH ARMS TO REST: " + " | ".join(f"{n}: {s}" for n, s in last["park"].items())
                      + (". They are held where they are. Stop again (Ctrl-C) to let them go: THEY WILL DROP." if real and not nero else
                         ". They hold where they are (the lab's helper keeps them on, or stopped them): look at them, then park them with tele.sh." if real else ""), flush=True)  # fmt: skip
            if not real or nero or stops[0] > 1:
                break
    closing.set()
    for th in threads:
        th.join(timeout=2.0)
    server.stop()
    if view is not None:
        view.close()
    pair.close()
    if episodes is not None:
        rec_end = episodes.close()
        print(f"demos: {rec_end['saved']} saved, {rec_end['discarded']} discarded, {rec_end['refused']} not started"
              + (f"; RECORDING ERROR: {rec_end['error']}" if rec_end.get("error") else ""), flush=True)
    if log:
        log.close()
    out = {"result": "stopped", "arms": a.arms, "steps": last["steps"], "ended_by": ended[0], "at_rest": phase[0] in ("parked", "folded"),
           "parked_off": phase[0] == "folded"}
    if go is not None:
        arrived = go_state["result"] in ("there", "already there")
        out.update(go={"arm": go[0], "to": go[1], "result": go_state["result"], "arrived": arrived}, holding=True)
        print(json.dumps(out), flush=True)
        return 0 if arrived else 3
    print(json.dumps(out), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
