"""Forward kinematics for Unitree G1, computed from the official URDF. Needs only numpy.
All poses are relative to the pelvis: x forward, y left, z up (metres, radians)."""
import argparse
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np

# SDK motor index -> URDF joint name (order of rt/lowstate motor_state)
JOINTS = [f"{s}_{n}_joint" for s in ("left", "right") for n in
          ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")]
JOINTS += ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]
JOINTS += [f"{s}_{n}_joint" for s in ("left", "right") for n in
           ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
            "wrist_roll", "wrist_pitch", "wrist_yaw")]

def _vec(el, key, default):
    return np.array([float(v) for v in (el.get(key, default) if el is not None else default).split()])

def _rot(axis, a):
    x, y, z = axis / np.linalg.norm(axis)
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K

def _rpy(r, p, y):
    return _rot(np.array([0, 0, 1.]), y) @ _rot(np.array([0, 1., 0]), p) @ _rot(np.array([1., 0, 0]), r)

class G1FK:
    def __init__(self, dof=29):
        path = Path(__file__).with_name(f"g1_{dof}dof_rev_1_0.urdf")
        self.joints, self.limits = {}, {}   # joints: child link -> joint data
        for j in ET.parse(path).getroot().findall("joint"):
            o = j.find("origin")
            T = np.eye(4)
            T[:3, :3] = _rpy(*_vec(o, "rpy", "0 0 0"))
            T[:3, 3] = _vec(o, "xyz", "0 0 0")
            name, kind = j.get("name"), j.get("type")
            self.joints[j.find("child").get("link")] = (
                name, kind, j.find("parent").get("link"), T, _vec(j.find("axis"), "xyz", "1 0 0"))
            if kind == "revolute":
                lim = j.find("limit")
                self.limits[name] = (float(lim.get("lower")), float(lim.get("upper")))
        links = self.joints
        hand = lambda s: next(l for l in (f"{s}_rubber_hand", f"{s}_wrist_roll_rubber_hand") if l in links)
        self.tips = {"left_hand": hand("left"), "right_hand": hand("right"),
                     "left_foot": "left_ankle_roll_link", "right_foot": "right_ankle_roll_link"}

    def pose(self, q, tip):
        """q: {joint_name: angle}; missing joints = 0. Returns a 4x4 pelvis->tip matrix."""
        link, T = self.tips.get(tip, tip), np.eye(4)
        while link in self.joints:
            name, kind, parent, origin, axis = self.joints[link]
            M = np.eye(4)
            if kind == "revolute":
                M[:3, :3] = _rot(axis, q.get(name, 0.0))
            T = origin @ M @ T
            link = parent
        return T

    def report(self, q):
        for tip in self.tips:
            T = self.pose(q, tip)
            R = T[:3, :3]
            rpy = np.degrees([np.arctan2(R[2, 1], R[2, 2]), np.arcsin(np.clip(-R[2, 0], -1, 1)),
                              np.arctan2(R[1, 0], R[0, 0])])
            print(f"{tip:11s} xyz[m]={np.round(T[:3, 3], 4)}  rpy[deg]={np.round(rpy, 1)}")

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Offline FK. Example: left_elbow=30 left_shoulder_pitch=-20")
    ap.add_argument("angles", nargs="*", help="joint=degrees")
    ap.add_argument("--dof", type=int, choices=(23, 29), default=29)
    a = ap.parse_args()
    fk, q = G1FK(a.dof), {}
    for item in a.angles:
        name, val = item.split("=")
        name = name if name.endswith("_joint") else name + "_joint"
        if name not in fk.limits:
            ap.error(f"unknown joint {name}")
        q[name] = np.radians(float(val))
    fk.report(q)
