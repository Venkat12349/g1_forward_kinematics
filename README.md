# Unitree G1: forward kinematics and simulation

## Files
| File | Purpose |
|---|---|
| `g1_fk.py` | Forward kinematics: joint angles to hand and foot poses |
| `g1_sim.py` | Shows the motion in MuJoCo and compares positions with `g1_fk.py` |
| `g1_move.py` | Moves arms and waist yaw on the real robot |
| `*.urdf` | Unitree robot descriptions, used by `g1_fk.py` |
| `*.xml`, `meshes/` | Unitree MuJoCo models and 3D shapes, used by `g1_sim.py` |

Keep all files in one folder.

## Install
Python 3 is required.

    pip install numpy mujoco

## Forward kinematics

    python3 g1_fk.py left_elbow=30 left_shoulder_pitch=-20
    python3 g1_fk.py --dof 23 right_elbow=45

- Input: `joint=degrees`. Joints you leave out are 0. Joint limits are not checked here.
- Output: position `xyz` in metres and orientation `rpy` in degrees for both hands and feet.
- Frame: relative to the pelvis, with x forward, y left, z up.

Use it from your own code (angles in **radians**, full joint names):

    from g1_fk import G1FK

    fk = G1FK(dof=29)
    T = fk.pose({"left_elbow_joint": 0.5}, "left_hand")   # 4x4 matrix
    print(T[:3, 3])                                       # position

## Simulation

    python3 g1_sim.py left_elbow=60 left_shoulder_roll=30
    python3 g1_sim.py --check left_elbow=60     # numbers only, no window

On macOS, use `mjpython` instead of `python3` to open the window.

The robot moves between the zero pose and your angles every 3 seconds. Close the window to stop. Angles outside the joint limits are rejected.

**Limitation:** this is kinematic only. There is no gravity, contact, collision checking or balance, and it does not use the Unitree SDK.

## Joint names
Replace `left` with `right` for the other side. The `_joint` ending is optional on the command line.

- Arm: `left_shoulder_pitch`, `left_shoulder_roll`, `left_shoulder_yaw`, `left_elbow`, `left_wrist_roll`, `left_wrist_pitch`*, `left_wrist_yaw`*
- Leg: `left_hip_pitch`, `left_hip_roll`, `left_hip_yaw`, `left_knee`, `left_ankle_pitch`, `left_ankle_roll`
- Waist: `waist_yaw`, `waist_roll`*, `waist_pitch`*

\* 29-joint model only.

## Real robot (later)
`g1_move.py` needs [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python). It has been run only against a simulated SDK, never on hardware.

    python3 g1_move.py eth0 left_elbow=60

Replace `eth0` with your network interface. The robot must be standing in balance mode. Keep the area clear, support the robot with a gantry for the first run, and have someone on the remote ready to stop it. There is no self-collision check.

## Troubleshooting
| Problem | Fix |
|---|---|
| `No module named g1_fk` | Run from the folder that holds the files |
| `unknown joint` | Check the spelling, and whether your model has that joint |
| Mesh or XML file not found | Unzip the whole package, including `meshes/` |
| No window on a remote server | Use `--check`, or run on a computer with a display |
