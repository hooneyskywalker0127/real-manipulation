# Real AI Worker: after the drive back, hold the object out -- the arm that holds it goes slowly to PRESENT_Q
# (forearm level, pointing ahead), gripper kept commanded closed (current-based grip: commanding the measured
# angle would release the squeeze).
#   python3 tools/aiw_present.py            prints, sends nothing
#   python3 tools/aiw_present.py --send     SIDE=r|l (default r), --secs 8
import argparse
import os

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

SIDE = os.environ.get("SIDE", "r")
ARM = [f"arm_{SIDE}_joint{i}" for i in range(1, 8)]
GRIP = f"gripper_{SIDE}_joint1"
PRESENT_Q = [float(v) for v in os.environ.get("PRESENT_Q", "0,0,0,-1.57,0,0,0").split(",")]
CLOSED = 1.1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--send", action="store_true")
    ap.add_argument("--secs", type=float, default=8.0)
    a = ap.parse_args()
    rclpy.init()
    node = Node("aiw_present")
    cur = {}
    node.create_subscription(JointState, "/joint_states", lambda m: cur.update(zip(m.name, m.position)), 10)
    while not all(j in cur for j in ARM + [GRIP]):
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f"[aiw_present] now {[round(cur[j], 2) for j in ARM]} grip {cur[GRIP]:.2f} -> {PRESENT_Q} in {a.secs:.0f} s")
    if not a.send:
        print("[aiw_present] dry run; add --send to move"); return
    cl = ActionClient(node, FollowJointTrajectory, f"/arm_{SIDE}_controller/follow_joint_trajectory")
    cl.wait_for_server()
    g = FollowJointTrajectory.Goal()
    g.trajectory.joint_names = ARM + [GRIP]
    g.trajectory.points.append(JointTrajectoryPoint(positions=PRESENT_Q + [CLOSED],
                                                    time_from_start=Duration(sec=int(a.secs))))
    fut = cl.send_goal_async(g); rclpy.spin_until_future_complete(node, fut)
    res = fut.result().get_result_async(); rclpy.spin_until_future_complete(node, res)
    print(f"[aiw_present] done, error_code {res.result().result.error_code}")


if __name__ == "__main__":
    main()
