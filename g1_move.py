"""Move G1 arm / waist-yaw joints through rt/arm_sdk while Unitree's controller keeps balance.
Usage: python3 g1_move.py eth0 left_elbow=40 left_shoulder_roll=20   (absolute degrees)"""
import argparse, time
import numpy as np
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC
from g1_fk import G1FK, JOINTS

ARM_SDK = list(range(12, 29))   # waist + both arms
WEIGHT = 29                     # motor_cmd[29].q blends arm_sdk in (1) or out (0)
DT, KP, KD, SPEED = 0.02, 60.0, 1.5, 0.4   # SPEED = peak joint speed, rad/s

ap = argparse.ArgumentParser()
ap.add_argument("interface", help="network interface wired to the robot, e.g. eth0")
ap.add_argument("targets", nargs="+", help="joint=degrees")
ap.add_argument("--dof", type=int, choices=(23, 29), default=29)
args = ap.parse_args()

fk = G1FK(args.dof)
targets = {}
for item in args.targets:
    name, val = item.split("=")
    name = name if name.endswith("_joint") else name + "_joint"
    i = JOINTS.index(name) if name in JOINTS else -1
    if i not in ARM_SDK or name not in fk.limits:
        ap.error(f"{name}: only arm joints and waist joints present on your model can be moved")
    if name in ("waist_roll_joint", "waist_pitch_joint"):
        ap.error("waist roll/pitch are disabled here (locked on many units, affect balance)")
    lo, hi = fk.limits[name]
    v = float(np.radians(float(val)))
    if not lo + 0.05 <= v <= hi - 0.05:
        ap.error(f"{name}: allowed {np.degrees(lo+0.05):.0f} to {np.degrees(hi-0.05):.0f} deg")
    targets[i] = v

state, stamp = None, 0.0
def on_state(msg):
    global state, stamp
    state, stamp = msg, time.monotonic()

ChannelFactoryInitialize(0, args.interface)
pub = ChannelPublisher("rt/arm_sdk", LowCmd_); pub.Init()
sub = ChannelSubscriber("rt/lowstate", LowState_); sub.Init(on_state, 10)
t0 = time.monotonic()
while state is None:
    if time.monotonic() - t0 > 5:
        raise SystemExit("No rt/lowstate. Check cable, IP (192.168.123.x) and interface name.")
    time.sleep(0.05)

start = {i: state.motor_state[i].q for i in ARM_SDK}
goal = {**start, **targets}
q_now = {JOINTS[i]: state.motor_state[i].q for i in range(29)}
print("Current pose:"); fk.report(q_now)
print("Target pose:");  fk.report({**q_now, **{JOINTS[i]: v for i, v in targets.items()}})
if input("Area clear, e-stop remote in hand? Type yes to move: ").strip().lower() != "yes":
    raise SystemExit("Cancelled.")

# re-read: the robot may have shifted while waiting at the prompt
start = {i: state.motor_state[i].q for i in ARM_SDK}
goal = {**start, **targets}

cmd, crc = unitree_hg_msg_dds__LowCmd_(), CRC()
last_q, weight = dict(start), 0.0

def send(q, w):
    global last_q, weight
    cmd.motor_cmd[WEIGHT].q = w
    for i in ARM_SDK:
        m = cmd.motor_cmd[i]
        m.q, m.dq, m.tau, m.kp, m.kd = float(q[i]), 0.0, 0.0, KP, KD
    cmd.crc = crc.Crc(cmd)
    pub.Write(cmd)
    last_q, weight = dict(q), w
    time.sleep(DT)

def move(a, b):
    # cosine profile: zero velocity at both ends, peak = SPEED
    dist = max(abs(b[i] - a[i]) for i in ARM_SDK)
    n = int(max(2.0, dist * np.pi / (2 * SPEED)) / DT)
    for k in range(1, n + 1):
        if time.monotonic() - stamp > 0.2:
            raise RuntimeError("Lost robot state, releasing.")
        s = 0.5 - 0.5 * np.cos(np.pi * k / n)
        send({i: a[i] + s * (b[i] - a[i]) for i in ARM_SDK}, 1.0)

try:
    for k in range(1, 101):              # take over gently (2 s)
        send(start, k / 100)
    move(start, goal)
    print("Reached. Measured pose:")
    fk.report({JOINTS[i]: state.motor_state[i].q for i in range(29)})
    input("Press Enter to return...")
    move(goal, start)
except KeyboardInterrupt:
    print("\nInterrupted, releasing.")
finally:
    q_hold, w0 = dict(last_q), weight
    for k in range(99, -1, -1):          # hand control back (2 s)
        send(q_hold, w0 * k / 100)
