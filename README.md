# SO-101 simulation playground

Practice for the SO-101 arm before the hardware arrives: the official MuJoCo model,
an inverse-kinematics solver, and a scripted pick-and-place. Runs on the CPU, no GPU needed.

Parts list, 7.4V vs 12V servos, and printing notes: [docs/hardware.md](docs/hardware.md).

![IK pose](media/ik_pose.png)

## Setup (already done on this laptop)

```bash
python -m venv .venv && .venv/bin/pip install -r requirements.txt
# the SO-101 model from MuJoCo Menagerie (19 MB, model files only)
git clone --depth 1 --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git third_party/mujoco_menagerie
git -C third_party/mujoco_menagerie sparse-checkout set robotstudio_so101
```

## Run

```bash
# look at the arm, drag joints with the sliders on the right
.venv/bin/python -m mujoco.viewer --mjcf=third_party/mujoco_menagerie/robotstudio_so101/scene.xml

# IK: put the fingertips at (x, y, z) in metres
.venv/bin/python scripts/so101_ik.py 0.25 0.05 0.10            # any orientation
.venv/bin/python scripts/so101_ik.py 0.22 0.00 0.04 --down     # fingers pointing down
.venv/bin/python scripts/so101_ik.py 0.20 -0.10 0.05 --yaw 30  # down, jaws turned 30 deg
.venv/bin/python scripts/so101_ik.py 0.22 0.00 0.04 --down --view   # watch the servos drive there

# scripted pick-and-place (exit code 0 = box landed on the target)
.venv/bin/python scripts/pick_place_demo.py --view
.venv/bin/python scripts/pick_place_demo.py --box 0.20 0.10 --place 0.22 -0.12
MUJOCO_GL=egl .venv/bin/python scripts/pick_place_demo.py --video media/run.mp4   # headless recording
```

## Facts about the arm learned here

- **Frame:** origin at the base, +x straight ahead, z up, metres. At all-zero joint angles the
  arm sticks straight out with the fingertips at (0.39, 0, 0.25).
- **Reach:** fingertips get about 0.48 m out at most.
- **Top-down grasps are limited.** `wrist_flex` stops at ±95°, so the gripper can only point
  straight down in a band near the table, about 0.15–0.27 m from the base and below roughly
  5–9 cm. Above that, IK returns the closest pose it can reach. This applies to the real arm too.
- **The jaws are not centred on `gripperframe`.** The fixed jaw is 20 mm to one side and the moving
  jaw closes toward it. Aim 8 mm off the object's centre so the fixed jaw clears it.
- **Servo model:** position control, kp ≈ 998, torque capped at 2.94 N·m (STS3215, 7.4 V).

## Layout

- `scripts/so101_ik.py`: damped-least-squares IK (position, plus optional "down" or a full orientation)
- `scripts/pick_place_demo.py`: straight-line fingertip moves, IK at 200 Hz, contact physics
- `third_party/`: downloaded model, not edited
- `media/`: rendered outputs
- `docs/hardware.md`: what to buy (Indian sellers), servo choice, printing

## Roadmap

1. **Order parts** ([docs/hardware.md](docs/hardware.md)) and print the gauges, then the arms.
2. **Learning pipeline in simulation, while parts ship:** install LeRobot (needs Python 3.12+, CPU-only
   PyTorch), turn `pick_place_demo.py` into a generator of about 50 LeRobot-format demonstrations with
   camera images, train ACT on Colab, and evaluate the policy back in simulation.
3. **Hardware:** set servo IDs before assembly, assemble, calibrate, teleoperate, record about 50 real
   demonstrations, train on Colab, and run the policy on the follower.
