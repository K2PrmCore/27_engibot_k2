import argparse
import csv
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from engibot_interfaces.msg import ControlCommand

ap = argparse.ArgumentParser()
ap.add_argument("--out", default="/tmp/swerve_rec.csv")
ap.add_argument("--sec", type=float, default=90.0)
args = ap.parse_args()

rclpy.init()
node = Node("swerve_rec")
qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)

state = {"mode": 0, "gen": 0, "seq": 0, "vx": 0.0, "vy": 0.0, "wz": 0.0, "names": None}
f = open(args.out, "w", newline="")
w = csv.writer(f)
nrows = 0


def ctrl_cb(msg):
    state["mode"] = int(msg.swerve_mode)
    state["gen"] = int(msg.authorization_generation)
    state["seq"] = int(msg.sequence)
    tw = msg.chassis_twist
    state["vx"] = tw.linear.x
    state["vy"] = tw.linear.y
    state["wz"] = tw.angular.z


def js_cb(msg):
    global nrows
    names = list(msg.name)
    if state["names"] is None:
        state["names"] = names
        hdr = ["t_ns", "mode", "gen", "seq", "vx", "vy", "wz"]
        for n in names:
            hdr += [n + "_pos", n + "_vel", n + "_eff"]
        w.writerow(hdr)
    pos = {n: 0.0 for n in state["names"]}
    vel = dict(pos)
    eff = dict(pos)
    for i, n in enumerate(names):
        if i < len(msg.position):
            pos[n] = msg.position[i]
        if i < len(msg.velocity):
            vel[n] = msg.velocity[i]
        if i < len(msg.effort):
            eff[n] = msg.effort[i]
    row = [time.monotonic_ns(), state["mode"], state["gen"], state["seq"],
           round(state["vx"], 4), round(state["vy"], 4), round(state["wz"], 4)]
    for n in state["names"]:
        row += [round(pos[n], 5), round(vel[n], 5), round(eff[n], 5)]
    w.writerow(row)
    nrows += 1
    if nrows % 50 == 0:
        f.flush()


node.create_subscription(JointState, "/joint_states", js_cb, qos)
node.create_subscription(ControlCommand, "/robot/control", ctrl_cb, qos)

t0 = time.monotonic()
while time.monotonic() - t0 < args.sec:
    rclpy.spin_once(node, timeout_sec=0.05)
f.flush()
f.close()
print("records written", args.out, nrows)
