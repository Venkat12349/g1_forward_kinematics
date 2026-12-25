"""Show G1 joint motion in MuJoCo (kinematics only: no gravity, contact or balance).
Usage: python3 g1_sim.py left_elbow=60 left_shoulder_roll=30   (absolute degrees)"""
import argparse, time
from pathlib import Path
import numpy as np
import mujoco, mujoco.viewer
from g1_fk import G1FK

ap = argparse.ArgumentParser()
ap.add_argument("targets", nargs="+", help="joint=degrees")
ap.add_argument("--dof", type=int, choices=(23, 29), default=29)
ap.add_argument("--check", action="store_true", help="no window: only compare FK with MuJoCo")
args = ap.parse_args()

fk, target = G1FK(args.dof), {}
for item in args.targets:
    name, val = item.split("=")
    name = name if name.endswith("_joint") else name + "_joint"
    if name not in fk.limits:
        ap.error(f"unknown joint {name}")
    lo, hi = fk.limits[name]
    target[name] = float(np.radians(float(val)))
    if not lo <= target[name] <= hi:
        ap.error(f"{name}: allowed {np.degrees(lo):.0f} to {np.degrees(hi):.0f} deg")

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name(f"g1_{args.dof}dof_rev_1_0.xml")))
data = mujoco.MjData(model)

def set_pose(s):
    """s = 0 is the zero pose, s = 1 is the target."""
    for name, angle in target.items():
        data.qpos[model.joint(name).qposadr[0]] = s * angle
    mujoco.mj_forward(model, data)

def compare():
    pelvis = data.body("pelvis")
    R = pelvis.xmat.reshape(3, 3)
    for tip in ("left_hand", "right_hand"):
        side = tip.split("_")[0]
        # hand meshes are fixed to the last wrist body, so compare that body
        link = f"{side}_wrist_yaw_link" if args.dof == 29 else fk.joints[fk.tips[tip]][2]
        mj = R.T @ (data.body(link).xpos - pelvis.xpos)
        mine = fk.pose(target, link)[:3, 3]
        print(f"{link:24s} mine={np.round(mine, 4)}  mujoco={np.round(mj, 4)}  "
              f"diff={np.linalg.norm(mine - mj) * 1000:.3f} mm")

set_pose(1.0)
compare()
if not args.check:
    with mujoco.viewer.launch_passive(model, data) as viewer:
        t0 = time.time()
        while viewer.is_running():
            set_pose(0.5 - 0.5 * np.cos((time.time() - t0) * np.pi / 3))  # 3 s out, 3 s back
            viewer.sync()
            time.sleep(0.01)
