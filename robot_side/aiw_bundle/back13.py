# Send the whole real13 plan in reverse with the gripper held open, at half speed, to arm_r_controller.
import json, sys, numpy as np, rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
J = [f"arm_r_joint{i}" for i in range(1, 8)] + ["gripper_r_joint1"]
t = json.load(open("/workspace/aiw/real-manipulation/work/aiw/real13/trajectory.json"))
rows = [f["joint_position"][:8] for f in t["frames"]][::-1]
for r_ in rows: r_[7] = 0.0     # gripper stays open on the way back
fps = float(t.get("fps", 30)) / 2.0
rclpy.init(); n = Node("retract"); cur = {}
n.create_subscription(JointState, "/joint_states", lambda m: cur.update(zip(m.name, m.position)), 10)
while not all(j in cur for j in J): rclpy.spin_once(n, timeout_sec=0.1)
off = max(abs(cur[j] - v) for j, v in zip(J, rows[0]))
print("start offset to first point: %.3f rad" % off)
if off > 0.25: raise SystemExit("too far from the planned path; not sending")
g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = J
lead = 3.0
for i, r in enumerate(rows):
    tt = lead + i / fps
    g.trajectory.points.append(JointTrajectoryPoint(positions=[float(v) for v in r], time_from_start=Duration(sec=int(tt), nanosec=int((tt % 1) * 1e9))))
print("points", len(rows), "duration %.1f s" % (lead + len(rows) / fps), "last", [round(v, 3) for v in rows[-1]])
if "--send" not in sys.argv: raise SystemExit("dry run")
c = ActionClient(n, FollowJointTrajectory, "/arm_r_controller/follow_joint_trajectory"); c.wait_for_server()
f = c.send_goal_async(g); rclpy.spin_until_future_complete(n, f); r = f.result().get_result_async(); rclpy.spin_until_future_complete(n, r)
print("error_code", r.result().result.error_code)
