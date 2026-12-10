"""Bimanual NERO (the Nine Scale lab, PC tirth-ninescale): where the two arms stand, and the limits every target
passes. Pure data; no hardware here. The YAM's control (yam_control, yam_limits, yam_teleop) drives these arms
unchanged; only the arm layer (nero_sim / nero_real) and this file are the NERO's own.

World frame: RoboCore's `bench` frame of the lab's cell (places/nero_lab/scene.json in RoboCore): origin on the desk
top midway between the two arm bases, x toward the wall (where the arms work), y toward the left arm, z up. The
operator stands behind the arms facing the wall, so x is "forward" and y "left", as on the YAM. Metres and radians.

Placement (RoboCore's cell, from the lab's drilling drawing of 30 Nov 2026 and measured): both bases on the desk,
0.895 m apart centre to centre, 0.10 m from the desk's near edge, each turned 180 deg (its own x axis points away
from the wall): the arms reach back over themselves toward the wall. The kinematic and clearance models (arm,
gripper and its calibrated mount, the wrist camera brackets, the desk, the ext camera) are RoboCore's compiled cell
(`--cell`, build/cell/<hash>/scene.xml), so the lab's calibrations carry over.
"""

from __future__ import annotations

import dataclasses
import math

from yam_setup import RAMP_S, ArmSetup, Limits

BASE_SPACING = 0.895  # m, centre to centre (RoboCore's cell: measured; the drawing said 0.929)
# The grasp point's box. x: from the desk's near edge (-0.10) to 0.50: the wall's instruments (a roller mixer,
# racks; not in the model) stand from about x 0.50, so the grasp point stays off them. y: each arm's half of the
# desk (0.914 m) and 0.20 m past the middle; the clearance check keeps the two arms apart there. z: the desk top to
# 0.55 m (with the gripper pointing down the arm reaches the desk only 0.30-0.50 m from its base, and nothing above
# 0.30 m; pointing sideways it reaches higher).
BOX_NEAR, BOX_FAR, BOX_MID, BOX_TOP = -0.10, 0.50, 0.20, 0.55
LEFT = ArmSetup("left", "can0", (0.0, BASE_SPACING / 2, 0.0), math.pi, (BOX_NEAR, BOX_FAR, -BOX_MID, 0.90, 0.0, BOX_TOP))
RIGHT = ArmSetup("right", "can1", (0.0, -BASE_SPACING / 2, 0.0), math.pi, (BOX_NEAR, BOX_FAR, -0.90, BOX_MID, 0.0, BOX_TOP))
ARMS = (LEFT, RIGHT)

# The ready pose (both arms): the gripper 0.30 m over the desk, 0.38 m in front of the arm. The simulation starts
# there, and a session ends there (the real arms are then parked by the lab's helper). Until 2026-12-10 it was
# RoboCore's named pose `ready` (READY_LOW: the gripper straight down, 0.16 m over the desk): coming down into it at
# a session's start, an arm hit a thing standing there. The same spot 0.14 m higher, by the shoulder and the elbow
# alone (joints 2 and 4); the gripper then leans 22 deg forward, because straight down joint 7 is at its end stop
# from 0.25 m up. A route saved before starts at READY_LOW: it got READY as a new first point.
READY_LOW = [math.radians(v) for v in (0.9, 24.6, -1.3, 87.1, -8.3, -21.2, 66.6)]
READY = [0.015708, 0.157963, -0.022689, 1.399296, -0.144862, -0.37001, 1.162389]  # deg: 0.9, 9.1, -1.3, 80.2, -8.3, -21.2, 66.6

# Speed levels, named by the tool's top speed in cm/s: (tool m/s, turn deg/s, joint rad/s, gripper opening/s,
# clearance m). The real arms' helper (RoboCore's nero_side.py) walks every joint at no more than 0.35 rad/s
# (NERO_VMAX, 20 deg/s) as the lab starts it: above that a command only runs ahead of the arm, so the levels 5 and 7.5
# keep the joint speed at 0.35. Faster levels need the helper started with a higher NERO_VMAX (below).
SPEEDS = {5: (0.05, 15.0, 0.35, 1.0, 0.01), 7.5: (0.075, 22.5, 0.35, 1.0, 0.01), 10: (0.10, 30.0, 0.50, 1.5, 0.012),
          15: (0.15, 45.0, 0.70, 2.0, 0.015), 30: (0.30, 90.0, 1.2, 3.0, 0.02)}  # fmt: skip
# The real arms: 5 and 7.5 with the helper as the lab starts it; 15 needs the helper started with NERO_VMAX=0.7 (and the
# controller's own speed raised, NERO_SPEED_PCT=50): nero_real refuses a level faster than the helper's cap. 30:
# simulation only until 15 has been run on the arms.
REAL_SPEEDS = (5, 7.5, 10, 15)  # 10 (asked for on 2026-12-07, between the two tried) and 15 need the helper started faster
# rad: a joint is commanded at most this far ahead of where it is measured (yam_setup.Limits.joint_lead). From the
# 2026-12-07 speed-15 session: the real joints follow like a 2 rad/s^2, 0.16 s system (0.35 deg rms over 50 s); on the
# commands that tripped the helper (17.8 deg modelled, 16.7 recorded) this keeps the gap at 7.5 deg (the helper: 14.3)
JOINT_LEAD = 0.12
HELPER_VMAX_DEFAULT = 0.35  # rad/s, the helper's NERO_VMAX when not set


def limits_at(speed_cm_s: float, base: Limits | None = None) -> Limits:
    """The limits for one of the NERO's SPEEDS levels; every other limit as in yam_setup.Limits."""
    if speed_cm_s not in SPEEDS:
        raise ValueError(f"speed {speed_cm_s:g} cm/s is not a NERO level; the levels are {', '.join(f'{s:g}' for s in SPEEDS)}")
    v, w, j, g, c = SPEEDS[speed_cm_s]
    # Tracking (real arms): a joint further from this program's command than track_err plus track_lag_s of its recent
    # speed stops both arms. The helper walks each joint to its target at 0.35 rad/s and the controller follows at 20%
    # of its speed, so a moving NERO joint trails more than a YAM's; the helper's own watchdog (0.25 rad off ITS
    # command) is the first to stop an arm, and says why. Not yet measured on the arms.
    return dataclasses.replace(base or Limits(), tool_speed=v, tool_rot_speed=math.radians(w), joint_speed=j, grip_speed=g,
                               clearance=c, tip_gap=0.01, tool_accel=v / RAMP_S, tool_rot_accel=math.radians(w) / RAMP_S,
                               track_err=0.15, track_lag_s=0.5, joint_lead=JOINT_LEAD)  # fmt: skip
