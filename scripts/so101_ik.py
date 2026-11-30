"""Inverse kinematics for the SO-101 arm in MuJoCo.

Damped-least-squares IK on the `gripperframe` site (the fingertip point).
The SO-101 has 5 arm joints, so a full 6-D pose is not always reachable;
instead you ask for a position plus, optionally:
  - "down":   fingers point straight down (good for top-down grasps), any yaw
  - a yaw angle (radians): fingers down AND jaws rotated to that heading

CLI:
  python scripts/so101_ik.py 0.25 0.05 0.10            # solve, print joint angles
  python scripts/so101_ik.py 0.25 0.05 0.10 --down     # same, gripper pointing down
  python scripts/so101_ik.py 0.25 0.05 0.10 --render out.png
  python scripts/so101_ik.py 0.25 0.05 0.10 --view     # interactive MuJoCo viewer
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MODEL_DIR = ROOT / "third_party" / "mujoco_menagerie" / "robotstudio_so101"
SCENE = MODEL_DIR / "scene.xml"

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
DOWN = np.array([0.0, 0.0, -1.0])


@dataclass
class IKResult:
    q: np.ndarray          # 5 arm joint angles (rad), in ARM_JOINTS order
    pos_err: float         # metres
    ang_err: float         # radians (0 if no orientation requested)
    converged: bool


def target_rotation(yaw: float) -> np.ndarray:
    """Site orientation with fingers (site x) pointing down and site y at `yaw`."""
    x = DOWN
    y = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    z = np.cross(x, y)
    return np.column_stack([x, y, z])


class SO101IK:
    def __init__(self, model: mujoco.MjModel, site: str = "gripperframe"):
        self.m = model
        self.d = mujoco.MjData(model)  # scratch data, never stepped
        self.site = model.site(site).id
        jids = [model.joint(n).id for n in ARM_JOINTS]
        self.qadr = model.jnt_qposadr[jids]
        self.vadr = model.jnt_dofadr[jids]
        self.lo, self.hi = model.jnt_range[jids].T
        self._jp = np.zeros((3, model.nv))
        self._jr = np.zeros((3, model.nv))

    def fk(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Fingertip position and 3x3 orientation for arm angles q."""
        self.d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.site].copy(), self.d.site_xmat[self.site].reshape(3, 3).copy()

    def _errors(self, pos, R, target, orient):
        e_p = target - pos
        if orient is None:
            return e_p, np.zeros(3), None
        a = R[:, 0]
        if isinstance(orient, str):  # "down": constrain approach axis only
            e_o = np.cross(a, DOWN)
            proj = np.eye(3) - np.outer(a, a)  # leave rotation about the fingers free
        else:
            Rd = np.asarray(orient)
            e_o = 0.5 * sum(np.cross(R[:, i], Rd[:, i]) for i in range(3))
            proj = np.eye(3)
        return e_p, e_o, proj

    def solve(self, target, q0=None, orient=None, iters: int = 300,
              tol_pos: float = 1e-3, tol_ang: float = np.deg2rad(1.0),
              w_ang: float = 0.3, damping: float = 0.02) -> IKResult:
        """orient: None (position only), "down", or a 3x3 target rotation."""
        target = np.asarray(target, float)
        seeds = [np.asarray(q0, float)] if q0 is not None else []
        seeds.append(np.array([0.0, -0.6, 0.9, 1.0, 0.0]))  # folded "ready" pose
        best = None
        for seed in seeds:
            res = self._solve_from(target, np.clip(seed, self.lo, self.hi), orient,
                                   iters, tol_pos, tol_ang, w_ang, damping)
            if res.converged:
                return res
            if best is None or res.pos_err + 0.05 * res.ang_err < best.pos_err + 0.05 * best.ang_err:
                best = res
        return best

    def _solve_from(self, target, q, orient, iters, tol_pos, tol_ang, w_ang, damping):
        q = q.copy()
        for _ in range(iters):
            pos, R = self.fk(q)
            e_p, e_o, proj = self._errors(pos, R, target, orient)
            if np.linalg.norm(e_p) < tol_pos and np.linalg.norm(e_o) < tol_ang:
                return IKResult(q, float(np.linalg.norm(e_p)), float(np.linalg.norm(e_o)), True)
            mujoco.mj_comPos(self.m, self.d)
            mujoco.mj_jacSite(self.m, self.d, self._jp, self._jr, self.site)
            Jp = self._jp[:, self.vadr]
            if proj is None:
                J, e = Jp, e_p
            else:
                J = np.vstack([Jp, w_ang * proj @ self._jr[:, self.vadr]])
                e = np.concatenate([e_p, w_ang * e_o])
            dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(len(e)), e)
            dq *= min(1.0, 0.2 / (np.abs(dq).max() + 1e-12))  # cap step at 0.2 rad
            q = np.clip(q + dq, self.lo, self.hi)
        pos, R = self.fk(q)
        e_p, e_o, _ = self._errors(pos, R, target, orient)
        return IKResult(q, float(np.linalg.norm(e_p)), float(np.linalg.norm(e_o)), False)


def render_png(model, data, path, width=640, height=480, azimuth=135, elevation=-25,
               distance=0.9, lookat=(0.15, 0.0, 0.1)):
    from PIL import Image
    cam = mujoco.MjvCamera()
    cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
    cam.lookat[:] = lookat
    with mujoco.Renderer(model, height, width) as r:
        r.update_scene(data, cam)
        Image.fromarray(r.render()).save(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("xyz", nargs=3, type=float, help="fingertip target in metres (base frame)")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--down", action="store_true", help="fingers point straight down")
    g.add_argument("--yaw", type=float, help="fingers down, jaws at this heading (degrees)")
    ap.add_argument("--render", metavar="PNG", help="save an offscreen image of the solution")
    ap.add_argument("--view", action="store_true", help="open the interactive viewer and drive the arm there")
    args = ap.parse_args()

    model = mujoco.MjModel.from_xml_path(str(SCENE))
    ik = SO101IK(model)
    orient = target_rotation(np.deg2rad(args.yaw)) if args.yaw is not None else ("down" if args.down else None)
    res = ik.solve(args.xyz, orient=orient)

    print(f"{'converged' if res.converged else 'NOT converged (closest reachable pose)'}: "
          f"position error {res.pos_err * 1000:.1f} mm, orientation error {np.rad2deg(res.ang_err):.1f} deg")
    for name, val in zip(ARM_JOINTS, res.q):
        print(f"  {name:14s} {np.rad2deg(val):8.2f} deg")

    data = mujoco.MjData(model)
    data.qpos[ik.qadr] = res.q
    data.ctrl[:5] = res.q
    mujoco.mj_forward(model, data)

    if args.render:
        render_png(model, data, args.render)
        print(f"saved {args.render}")

    if args.view:
        import time
        from mujoco import viewer
        data.qpos[:] = 0  # start from zero pose and let the servos drive it to the target
        with viewer.launch_passive(model, data) as v:
            while v.is_running():
                t0 = time.time()
                mujoco.mj_step(model, data)
                v.sync()
                time.sleep(max(0.0, model.opt.timestep - (time.time() - t0)))


if __name__ == "__main__":
    main()
