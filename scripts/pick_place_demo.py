"""Scripted pick-and-place on the simulated SO-101, driven by IK.

The arm picks a 4x4x6 cm box and puts it on a red target, using the same
position-controlled STS3215 servo model as the real follower arm. No learning
here: every motion is a straight-line fingertip path solved with IK at 200 Hz.

  python scripts/pick_place_demo.py                 # run headless, report success
  python scripts/pick_place_demo.py --video out.mp4 # also record (.mp4 needs ffmpeg, else use .gif)
  python scripts/pick_place_demo.py --view          # watch it live in the MuJoCo viewer
  python scripts/pick_place_demo.py --box 0.20 0.10 --place 0.22 -0.12
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import time

import mujoco
import numpy as np

from so101_ik import ARM_JOINTS, SCENE, SO101IK, target_rotation

GRIP_OPEN, GRIP_CLOSED = 1.0, -0.17   # rad; closed is past the box so the servo squeezes
GRASP_Z, CARRY_Z = 0.025, 0.09        # fingertip heights (m)
MIN_CLEAR_Z = 0.07                     # box top is at 6 cm; need 1 cm clearance above it
JAWS_ALONG_X = target_rotation(np.deg2rad(90))  # fingers down, jaws close along world x
# The fixed jaw sits 20 mm on the -x side of the gripperframe site, exactly a 4 cm
# box's half-width, so aim the site 8 mm to -x: the fixed jaw clears the box face
# and the moving jaw slides the box against it when closing.
JAW_CLEARANCE = np.array([-0.008, 0.0])


def down_ceiling(ik: SO101IK, xy, orient, z_hi=CARRY_Z, z_lo=GRASP_Z, step=0.005) -> float | None:
    """Highest fingertip z (<= z_hi) at xy where the gripper can point straight down.

    The wrist_flex joint stops at +/-95 deg, so pointing down is only possible in a
    band near the table; the band gets thinner as you reach further out."""
    seeds = np.random.default_rng(0).uniform(ik.lo, ik.hi, (8, len(ik.lo)))
    for z in np.arange(z_hi, z_lo - 1e-9, -step):
        if any(ik.solve([*xy, z], q0=s, orient=orient).converged for s in seeds):
            return float(z)
    return None


def build_model(box_xy, place_xy) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(SCENE))
    box = spec.worldbody.add_body(name="box", pos=[*box_xy, 0.03])
    box.add_freejoint()
    box.add_geom(name="box", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.02, 0.02, 0.03],
                 rgba=[0.1, 0.8, 0.2, 1], condim=3, friction=[1, 0.03, 0.003],
                 contype=2, conaffinity=1, solref=[0.01, 1])
    spec.worldbody.add_geom(name="target", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                            size=[0.035, 0.0005, 0], pos=[*place_xy, 0.0005],
                            rgba=[0.9, 0.1, 0.1, 0.6], contype=0, conaffinity=0)
    return spec.compile()


def smoothstep(s):
    return s * s * (3 - 2 * s)


def mat2quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R.reshape(-1))
    return q


def slerp_mat(R0, R1, s):
    """Rotation a fraction s of the way from R0 to R1."""
    q0, q1 = mat2quat(R0), mat2quat(R1)
    if q0 @ q1 < 0:
        q1 = -q1
    theta = np.arccos(np.clip(q0 @ q1, -1, 1))
    q = q1 if theta < 1e-6 else (np.sin((1 - s) * theta) * q0 + np.sin(s * theta) * q1) / np.sin(theta)
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, q / np.linalg.norm(q))
    return R.reshape(3, 3)


class Runner:
    """Steps physics at the model timestep while streaming servo targets."""

    def __init__(self, model, data, ik, frame_cb=None, fps=25):
        self.m, self.d, self.ik = model, data, ik
        self.act = [model.actuator(n).id for n in ARM_JOINTS]
        self.grip_act = model.actuator("gripper").id
        self.frame_cb, self.frame_every = frame_cb, max(1, round(1 / (fps * model.opt.timestep)))
        self.q_cmd = data.qpos[ik.qadr].copy()
        self.grip_cmd = GRIP_OPEN
        self.steps = 0
        self.worst_ik = 0.0

    def _step(self):
        self.d.ctrl[self.act] = self.q_cmd
        self.d.ctrl[self.grip_act] = self.grip_cmd
        mujoco.mj_step(self.m, self.d)
        self.steps += 1
        if self.frame_cb and self.steps % self.frame_every == 0:
            self.frame_cb()

    def move(self, target, duration, orient=None):
        """Straight-line fingertip move from the current commanded pose.

        orient: None (position only) or a 3x3 rotation, reached gradually (slerp)."""
        start, R_start = self.ik.fk(self.q_cmd)
        target = np.asarray(target, float)
        n = int(duration / self.m.opt.timestep)
        for i in range(1, n + 1):
            s = smoothstep(i / n)
            p = start + s * (target - start)
            R = None if orient is None else slerp_mat(R_start, orient, s)
            res = self.ik.solve(p, q0=self.q_cmd, orient=R, iters=50)
            self.q_cmd = res.q
            self.worst_ik = max(self.worst_ik, res.pos_err)
            self._step()

    def gripper(self, value, duration):
        self.grip_cmd = value
        self.hold(duration)

    def hold(self, duration):
        for _ in range(int(duration / self.m.opt.timestep)):
            self._step()


def run(box_xy, place_xy, view=False, video=None, fps=25):
    model = build_model(box_xy, place_xy)
    data = mujoco.MjData(model)
    ik = SO101IK(model)

    ready_tip = np.array([0.17, 0.0, 0.12])
    q_ready = ik.solve(ready_tip).q
    data.qpos[ik.qadr] = q_ready
    data.qpos[model.joint("gripper").qposadr[0]] = GRIP_OPEN
    mujoco.mj_forward(model, data)

    frames, renderer, viewer_handle = [], None, None
    cam = mujoco.MjvCamera()
    cam.azimuth, cam.elevation, cam.distance, cam.lookat[:] = 145, -28, 0.75, (0.18, 0.0, 0.05)

    if video:
        renderer = mujoco.Renderer(model, 360, 480)

    def on_frame():
        if renderer is not None:
            renderer.update_scene(data, cam)
            frames.append(renderer.render().copy())
        if viewer_handle is not None:
            viewer_handle.sync()
            time.sleep(model.opt.timestep * r.frame_every)

    r = Runner(model, data, ik, frame_cb=on_frame, fps=fps)

    grasp_xy = np.asarray(box_xy) + JAW_CLEARANCE
    # once grasped, the box centre sits -JAW_CLEARANCE from the site, so offset the drop point
    drop_xy = np.asarray(place_xy) + JAW_CLEARANCE
    down = JAWS_ALONG_X

    # carry as high as a straight-down gripper can reach at each end
    pick_z, drop_z = down_ceiling(ik, grasp_xy, down), down_ceiling(ik, drop_xy, down)
    for name, xy, z in [("box", box_xy, pick_z), ("place", place_xy, drop_z)]:
        if z is None or z < MIN_CLEAR_Z:
            print(f"{name} position {tuple(xy)} is outside the top-down workspace: the gripper can only "
                  f"point straight down up to z={0 if z is None else z:.3f} m there (need {MIN_CLEAR_Z} m "
                  f"to clear the box). Points roughly 0.15-0.27 m from the base work best.")
            return False
    print(f"carry heights: {pick_z:.3f} m over the box, {drop_z:.3f} m over the target")

    def script():
        r.hold(0.3)
        r.move([*grasp_xy, pick_z], 1.5, orient=down)     # above the box, rotating to point down
        r.move([*grasp_xy, GRASP_Z], 1.0, orient=down)    # straight down around the box
        r.gripper(GRIP_CLOSED, 0.8)
        r.move([*grasp_xy, pick_z], 1.0, orient=down)     # lift
        r.move([*drop_xy, drop_z], 1.6, orient=down)      # carry
        r.move([*drop_xy, GRASP_Z + 0.005], 1.0, orient=down)
        r.gripper(GRIP_OPEN, 0.6)
        r.move([*drop_xy, drop_z], 0.8, orient=down)      # back off
        r.move(ready_tip, 1.2)
        r.hold(0.5)

    if view:
        from mujoco import viewer
        with viewer.launch_passive(model, data) as v:
            viewer_handle = v
            script()
            while v.is_running():
                v.sync()
                time.sleep(0.05)
    else:
        script()

    box_pos = data.xpos[model.body("box").id]
    err = np.linalg.norm(box_pos[:2] - np.asarray(place_xy))
    upright = abs(data.xmat[model.body("box").id].reshape(3, 3)[2, 2]) > 0.95
    ok = err < 0.02 and box_pos[2] < 0.04 and upright
    print(f"box ended at ({box_pos[0]:.3f}, {box_pos[1]:.3f}, {box_pos[2]:.3f}); "
          f"{err * 1000:.0f} mm from target, {'upright' if upright else 'tipped over'} -> "
          f"{'SUCCESS' if ok else 'FAIL'}")
    print(f"sim time {data.time:.1f} s, worst IK tracking error {r.worst_ik * 1000:.1f} mm")

    if video:
        save_video(frames, video, fps)
        print(f"saved {video} ({len(frames)} frames)")
    return ok


def save_video(frames, path, fps):
    if path.endswith(".gif"):
        from PIL import Image
        imgs = [Image.fromarray(f).quantize(colors=128) for f in frames[::2]]
        imgs[0].save(path, save_all=True, append_images=imgs[1:], duration=int(2000 / fps), loop=0)
        return
    if not shutil.which("ffmpeg"):
        raise SystemExit("ffmpeg not found: use a .gif path instead")
    h, w, _ = frames[0].shape
    proc = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{w}x{h}", "-r", str(fps), "-i", "-", "-pix_fmt", "yuv420p",
         "-vcodec", "libx264", "-crf", "23", path], stdin=subprocess.PIPE)
    for f in frames:
        proc.stdin.write(f.tobytes())
    proc.stdin.close()
    proc.wait()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--box", nargs=2, type=float, default=[0.24, 0.06], metavar=("X", "Y"))
    ap.add_argument("--place", nargs=2, type=float, default=[0.18, -0.14], metavar=("X", "Y"))
    ap.add_argument("--video", help="output .mp4 or .gif")
    ap.add_argument("--view", action="store_true", help="watch in the interactive viewer")
    args = ap.parse_args()
    ok = run(args.box, args.place, view=args.view, video=args.video)
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
