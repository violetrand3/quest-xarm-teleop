"""Bimanual NERO: two SIMULATED arms behind the interface yam_control drives. NO HARDWARE.

The model is RoboCore's compiled cell of the lab (`--cell build/cell/<hash>`, its scene.xml): both arms at their
bases, the grippers on their calibrated mounts, the wrist camera brackets, the desk and the ext camera. RoboCore's
test blocks (free bodies) are left out. The arms are in the world (bench) frame already.

As in yam_sim: the simulated arms put the joints straight at each command (no motor dynamics), so a simulation shows
what the control decides, not how smoothly the real arms would follow.

Kinematics: mink's damped least-squares IK toward the tool target (the gripper's `tcp` site), started from the arm's
last command, inside the joint ranges less joint_margin. The NERO has 7 joints, one more than a pose needs: a light
posture task (toward the ready pose) settles the spare one, so the elbow does not wander.
Clearance: one MuJoCo model of the whole cell (its collision shapes, RoboCore's); a pair of parts is a problem when
  - the two arms come closer than lim.clearance (fingertips: lim.tip_gap),
  - an arm part comes closer to the desk ("the table", as on the YAM) than lim.clearance (fingertips: touching is
    allowed, pressing in is not; the base stands on it),
  - an arm part comes closer to the ext camera than lim.clearance,
  - two parts of the same arm overlap by more than 1 mm (the cell's own exclusions and neighbouring links aside).
"""

from __future__ import annotations

import functools
import math
import threading
from pathlib import Path
from typing import Mapping, Sequence

import mink
import mujoco
import numpy as np

from nero_setup import READY
from yam_setup import ArmSetup, Limits

N_ARM = 7
IK_SETTLED = 5e-6  # rad: an IK iteration that moves every joint less than this has settled
POSTURE_COST = 0.02  # the posture task's weight per joint (the tool's pose: 1)
SELF_OVERLAP = -0.001
TIPS = {"tool/left_pad", "tool/right_pad", "tool/left_finger", "tool/right_finger"}
FIXED = {"bench_0": "table", "ext/cam": "ext camera"}  # the desk is "the table", as yam_control names it (its desk rules look for that word)


def pose_to_T(pose: Sequence) -> np.ndarray:
    (x, y, z), (qx, qy, qz, qw) = pose
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                 [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                 [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]]  # fmt: skip
    T[:3, 3] = (x, y, z)
    return T


def T_to_pose(T: np.ndarray) -> tuple:
    q = np.empty(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(T[:3, :3]).flatten())  # (w, x, y, z)
    return (tuple(float(v) for v in T[:3, 3]), (float(q[1]), float(q[2]), float(q[3]), float(q[0])))


def load_cell(cell: Path) -> mujoco.MjModel:
    """RoboCore's compiled cell without its test blocks (bodies with a free joint)."""
    xml = Path(cell) / "scene.xml"
    if not xml.is_file():
        raise FileNotFoundError(f"{xml} does not exist: --cell names RoboCore's compiled cell folder (build/cell/<hash>)")
    spec = mujoco.MjSpec.from_file(str(xml))
    for b in list(spec.bodies):
        if b.name and any(j.type == mujoco.mjtJoint.mjJNT_FREE for j in b.joints):
            spec.delete(b)
    return spec.compile()


def _one_at_a_time(f):
    """The MuJoCo data these methods share (the IK's and FK's configurations, the clearance model) is used by one
    thread at a time. The control step (scheduler thread) and the status line (main thread: the saved routes' "where
    is the arm") both call fk; at the same time on one MjData, mink's update raced (2026-12-11, 21:39: "mj_makeConstraint:
    nefc under-allocation", the live program died in the middle of a session)."""

    @functools.wraps(f)
    def g(self, *a, **k):
        with self._mj:
            return f(self, *a, **k)

    return g


class SimNeroPair:
    sim = True
    n_arm = N_ARM

    def __init__(self, arms: Sequence[ArmSetup], lim: Limits, cell: Path, ik_iters: int = 15):  # 15: the slowest steps stay under half the 20 ms period
        self._mj = threading.RLock()  # see _one_at_a_time
        self.lim, self.ik_iters = lim, ik_iters
        self.arms = {a.name: a for a in arms}
        self.names = tuple(self.arms)
        self.model = load_cell(cell)
        m = self.model
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)  # noqa: E731
        self.qadr, self.dadr, self.fadr, self.site = {}, {}, {}, {}
        for n in self.names:
            ids = [jid(f"{n}/joint{i + 1}") for i in range(N_ARM)]
            fids = [jid(f"{n}/tool/left_finger"), jid(f"{n}/tool/right_finger")]
            if min(ids + fids) < 0:
                raise ValueError(f"the cell has no arm '{n}' with joints joint1..joint7 and a gripper")
            self.qadr[n] = [int(m.jnt_qposadr[j]) for j in ids]
            self.dadr[n] = [int(m.jnt_dofadr[j]) for j in ids]
            self.fadr[n] = [int(m.jnt_qposadr[j]) for j in fids]
            self.site[n] = f"{n}/tool/tcp"
        any_arm = self.names[0]
        self.ranges = [tuple(float(v) for v in m.jnt_range[jid(f"{any_arm}/joint{i + 1}")]) for i in range(N_ARM)]
        self.slide = tuple(float(v) for v in m.jnt_range[jid(f"{any_arm}/tool/left_finger")])
        # The neutral configuration every IK and FK starts from: both arms ready, grippers closed. An arm's IK moves
        # only its own joints (the others do not change its tool), and the other arm's place does not matter to it.
        self.q0 = np.array(m.qpos0)
        for n in self.names:
            self.q0[self.qadr[n]] = READY
        # IK limits: every arm joint joint_margin inside its range (the fingers' 0.05 m travel stays as it is)
        self.lm = load_cell(cell)
        for n in self.names:
            for i in range(N_ARM):
                j = jid(f"{n}/joint{i + 1}")
                self.lm.jnt_range[j] = (self.lm.jnt_range[j][0] + lim.joint_margin, self.lm.jnt_range[j][1] - lim.joint_margin)
        self.ik_limits = [mink.ConfigurationLimit(self.lm)]
        self.cfg = {n: mink.Configuration(m, self.q0.copy()) for n in self.names}
        self.posture = {}
        for n in self.names:
            cost = np.zeros(m.nv)
            cost[self.dadr[n]] = POSTURE_COST
            t = mink.PostureTask(m, cost=cost)
            t.set_target(self.q0)
            self.posture[n] = t
        self.state = {n: list(READY) + [1.0] for n in self.names}
        self._build_clearance_model()

    # --- the interface yam_control uses ----------------------------------------------------------------------
    def joint_ranges(self, name: str) -> list[tuple[float, float]]:
        return list(self.ranges)

    def joints(self, name: str) -> list[float]:
        return list(self.state[name])

    def command(self, name: str, q: Sequence[float]) -> None:
        self.state[name] = [float(v) for v in q]

    def _full(self, name: str, q7: Sequence[float], grip: float = 0.0, base: np.ndarray | None = None) -> np.ndarray:
        q = (self.q0 if base is None else base).copy()
        q[self.qadr[name]] = q7[:N_ARM]
        q[self.fadr[name]] = self.slide[0] + grip * (self.slide[1] - self.slide[0])
        return q

    @_one_at_a_time
    def fk(self, name: str, q7: Sequence[float]) -> tuple:
        c = self.cfg[name]
        c.update(self._full(name, q7))
        return T_to_pose(c.get_transform_frame_to_world(self.site[name], "site").as_matrix())

    @_one_at_a_time
    def solve(self, name: str, pose: Sequence, q7_init: Sequence[float], orientation_cost: float = 1.0) -> tuple[list[float], float, float]:
        """-> (joints, position error m, orientation error rad). orientation_cost < 1 lets the orientation give way
        to the position when both cannot be reached."""
        c = self.cfg[name]
        # a start outside the IK's limits (an arm switched on past a joint's margin) would make the step unsolvable:
        # the IK starts from the nearest inside them; joint_step keeps the real start's rule (may come back, not go further)
        q_init = [min(max(v, lo + self.lim.joint_margin), hi - self.lim.joint_margin) for v, (lo, hi) in zip(q7_init[:N_ARM], self.ranges)]
        c.update(self._full(name, q_init))
        task = mink.FrameTask(frame_name=self.site[name], frame_type="site", position_cost=1.0,
                              orientation_cost=orientation_cost, lm_damping=1.0)  # fmt: skip
        task.set_target(mink.SE3.from_matrix(pose_to_T(pose)))
        tasks = [task, self.posture[name]]
        err = task.compute_error(c)
        size, stuck = float(np.linalg.norm(err)), 0
        for _ in range(self.ik_iters):
            if np.linalg.norm(err[:3]) <= 1e-4 and np.linalg.norm(err[3:]) <= 1e-4:
                break
            vel = mink.solve_ik(c, tasks, 0.01, "quadprog", damping=1e-4, limits=self.ik_limits)
            c.integrate_inplace(vel, 0.01)
            err = task.compute_error(c)
            if float(np.max(np.abs(vel))) * 0.01 < IK_SETTLED:
                break
            # A pose out of reach is never met; the error then shrinks by less and less. Two iterations in a row that
            # take off under 2% of it: settled (the out-of-reach steps otherwise ran all the iterations, three solves
            # per arm, and the slowest control steps took 16 ms of the 20)
            now = float(np.linalg.norm(err))
            stuck = stuck + 1 if now > size * 0.98 else 0
            size = now
            if stuck >= 2:
                break
        return [float(v) for v in c.q[self.qadr[name]]], float(np.linalg.norm(err[:3])), float(np.linalg.norm(err[3:]))

    def _set_clearance(self, q_by_name: Mapping[str, Sequence[float]]) -> None:
        d = self.cd
        for n, q in q_by_name.items():
            d.qpos[self.qadr[n]] = q[:N_ARM]
            g = q[N_ARM] if len(q) > N_ARM else 0.0
            d.qpos[self.fadr[n]] = self.slide[0] + g * (self.slide[1] - self.slide[0])
        # positions and contacts only (mj_forward would also work out the dynamics, which nothing here uses)
        mujoco.mj_kinematics(self.cm, d)
        mujoco.mj_collision(self.cm, d)

    @_one_at_a_time
    def clearance_problems(self, q_by_name: Mapping[str, Sequence[float]]) -> dict[str, float]:
        self._set_clearance(q_by_name)
        out: dict[str, float] = {}
        d = self.cd
        for c in d.contact[: d.ncon]:
            a, b = self.cm_part[c.geom1], self.cm_part[c.geom2]
            if a > b:
                a, b = b, a
            what = self._judge(a, b, float(c.dist))
            if what and (what not in out or c.dist < out[what]):
                out[what] = float(c.dist)
        return out

    @_one_at_a_time
    def approach_direction(self, q_by_name: Mapping[str, Sequence[float]], name: str) -> tuple | None:
        """As yam_sim: the direction (unit vector, world frame) in which arm `name` gets further from the OTHER arm
        where the two are closest and closer than allowed; None if they are not."""
        self._set_clearance(q_by_name)
        d, best = self.cd, None
        for c in d.contact[: d.ncon]:
            a, b = self.cm_part[c.geom1], self.cm_part[c.geom2]
            if name not in (a[0], b[0]) or "" in (a[0], b[0]) or a[0] == b[0]:
                continue
            if self._judge(*((a, b) if a <= b else (b, a)), float(c.dist)) and (best is None or c.dist < best[0]):
                sign = -1.0 if a[0] == name else 1.0  # the normal points from geom1 to geom2
                best = (float(c.dist), tuple(sign * float(v) for v in c.frame[:3]))
        return best[1] if best else None

    def rest(self, name: str) -> list[float]:
        """Where a session ends: the ready pose (the real arms are parked by the lab's helper afterwards)."""
        return list(READY)

    def place(self, name: str, q: Sequence[float]) -> None:
        """Put a simulated arm somewhere (test set-up). Not part of the arm interface."""
        self.command(name, q)

    def close(self) -> None:
        pass

    # --- clearance model ---------------------------------------------------------------------------------------
    def _build_clearance_model(self) -> None:
        self.cm = self.model
        self.cd = mujoco.MjData(self.cm)
        self.cd.qpos[:] = self.q0
        m = self.cm
        # contacts are reported from (sum of margins) apart: the clearance between two collision shapes
        for g in range(m.ngeom):
            if m.geom_contype[g] or m.geom_conaffinity[g]:
                m.geom_margin[g] = self.lim.clearance / 2
        name = lambda kind, i: mujoco.mj_id2name(m, kind, i) or ""  # noqa: E731
        self.cm_part = []  # per geom: (arm or "", part) e.g. ("left", "link3"), ("left", "tool/left_pad"), ("", "desk")
        for g in range(m.ngeom):
            b = name(mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
            arm = b.split("/", 1)[0] if "/" in b else ""
            self.cm_part.append((arm, b.split("/", 1)[1]) if arm in self.arms else ("", FIXED.get(b, b or "world")))

    def _judge(self, a: tuple, b: tuple, dist: float) -> str:
        (arm_a, part_a), (arm_b, part_b) = a, b
        lim = self.lim
        if arm_a == "":  # a fixed thing (sorted first)
            if arm_b == "":
                return ""
            if part_a == "table":
                if part_b == "base":
                    return ""
                if part_b in TIPS:
                    return f"{arm_b} fingertip pressing into the table" if dist < 0 else ""
                return f"{arm_b} {part_b} and the table" if dist < lim.clearance else ""
            return f"{arm_b} {part_b} and the {part_a}" if dist < lim.clearance else ""
        if arm_a != arm_b:
            gap = lim.tip_gap if part_a in TIPS and part_b in TIPS else lim.clearance
            return f"{arm_a} {part_a} and {arm_b} {part_b}" if dist < gap else ""
        if part_a.startswith("tool/") and part_b.startswith("tool/"):
            return ""
        return f"{arm_a} arm: {part_a} and {part_b} overlap" if dist < SELF_OVERLAP else ""


class SimView:
    """Browser view of the two simulated arms (viser), on loopback only: reach it through an SSH tunnel. Shows the
    cell's visual shapes, each arm's box and its current target. View only: no controls."""

    def __init__(self, pair: SimNeroPair, port: int):
        import viser

        self.pair = pair
        self.server = viser.ViserServer(host="127.0.0.1", port=port, verbose=False)
        m = pair.model
        self.vd = mujoco.MjData(m)
        self.vd.qpos[:] = pair.q0
        sc = self.server.scene
        sc.add_grid("/floor", width=2.0, height=1.2, cell_size=0.1, position=(0.2, 0.0, -0.001))
        self.handles = {}
        for g in range(m.ngeom):
            if m.geom_group[g] != 2:  # the cell's visual shapes
                continue
            col = tuple(int(c * 255) for c in m.geom_rgba[g][:3])
            t = m.geom_type[g]
            if t == mujoco.mjtGeom.mjGEOM_MESH:
                mid = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[mid] : m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
                f = m.mesh_face[m.mesh_faceadr[mid] : m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
                self.handles[g] = sc.add_mesh_simple(f"/cell/g{g}", v.copy(), f.copy(), color=col)
            elif t == mujoco.mjtGeom.mjGEOM_BOX:
                self.handles[g] = sc.add_box(f"/cell/g{g}", dimensions=tuple(2 * m.geom_size[g]), color=col)
        for n, a in pair.arms.items():
            x0, x1, y0, y1, z0, z1 = a.box
            sc.add_box(f"/boxes/{n}", dimensions=(x1 - x0, y1 - y0, z1 - z0), position=((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                       color=(80, 160, 255) if n == "left" else (255, 160, 80), opacity=0.08)  # fmt: skip
        self.targets = {n: sc.add_frame(f"/targets/{n}", axes_length=0.05, axes_radius=0.003) for n in pair.names}

    def show(self, q_by_name: Mapping[str, Sequence[float]], targets: Mapping[str, Sequence | None]) -> None:
        m, d, p = self.pair.model, self.vd, self.pair
        for n, q in q_by_name.items():
            d.qpos[p.qadr[n]] = q[:N_ARM]
            g = q[N_ARM] if len(q) > N_ARM else 0.0
            d.qpos[p.fadr[n]] = p.slide[0] + g * (p.slide[1] - p.slide[0])
        mujoco.mj_kinematics(m, d)
        with self.server.atomic():
            for g, h in self.handles.items():
                h.position = d.geom_xpos[g].copy()
                w = np.empty(4)
                mujoco.mju_mat2Quat(w, d.geom_xmat[g])
                h.wxyz = w
            for n, t in targets.items():
                self.targets[n].visible = t is not None
                if t is not None:
                    self.targets[n].position = t[0]
                    self.targets[n].wxyz = (t[1][3], t[1][0], t[1][1], t[1][2])

    def close(self) -> None:
        self.server.stop()

