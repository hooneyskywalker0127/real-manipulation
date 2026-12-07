#!/usr/bin/env python3
"""Lift / head posture for the plan step.  set: remember the current values, then move (lift never below -0.23 m).
restore: go back to the remembered values.   python3 posture.py set --lift -0.23   |   python3 posture.py restore"""
import argparse, json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
FILE = '/workspace/fetch_posture.json'; LIFT_MIN = -0.23
ap = argparse.ArgumentParser(); ap.add_argument('cmd', choices=['set', 'restore']); ap.add_argument('--lift', type=float); ap.add_argument('--head1', type=float); ap.add_argument('--fresh', action='store_true', help='remember the current values (first call of a run)'); a = ap.parse_args()
rclpy.init(); n = Node('posture'); J = {}
n.create_subscription(JointState, '/joint_states', lambda m: J.update(dict(zip(m.name, m.position))), qos_profile_sensor_data)
head = n.create_publisher(JointTrajectory, '/leader/joystick_controller_left/joint_trajectory', 10)
lift = n.create_publisher(JointTrajectory, '/leader/joystick_controller_right/joint_trajectory', 10)
t = time.time()
while time.time() - t < 4 and 'lift_joint' not in J: rclpy.spin_once(n, timeout_sec=0.1)
cur = {k: J[k] for k in ('lift_joint', 'head_joint1', 'head_joint2')}; print('now', {k: round(v, 3) for k, v in cur.items()})
if a.cmd == 'set':
    import os
    if a.fresh or not os.path.exists(FILE): json.dump(cur, open(FILE, 'w'))
    tgt = dict(cur)
    if a.lift is not None: tgt['lift_joint'] = max(a.lift, LIFT_MIN)
    if a.head1 is not None: tgt['head_joint1'] = a.head1
else: tgt = json.load(open(FILE))
tgt['lift_joint'] = max(tgt['lift_joint'], LIFT_MIN)
def send(pub, names, pos, sec):
    m = JointTrajectory(); m.joint_names = names; p = JointTrajectoryPoint(); p.positions = pos; p.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9)); m.points = [p]; pub.publish(m)
dl = abs(tgt['lift_joint'] - cur['lift_joint']); dh = abs(tgt['head_joint1'] - cur['head_joint1'])
sec = max(3.0, dl / 0.03, dh / 0.3)                      # lift at most 3 cm/s, head at most 0.3 rad/s
time.sleep(1)
if dl > 0.005: send(lift, ['lift_joint'], [tgt['lift_joint']], sec)
if dh > 0.01: send(head, ['head_joint1', 'head_joint2'], [tgt['head_joint1'], cur['head_joint2']], sec)
t = time.time()
while time.time() - t < sec + 2: rclpy.spin_once(n, timeout_sec=0.1)
print('after', {k: round(J[k], 3) for k in ('lift_joint', 'head_joint1', 'head_joint2')})
