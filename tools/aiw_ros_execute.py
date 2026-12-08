# Real AI Worker: send the planned trajectory to the arm's own controller (SIDE=r|l, default the right arm).
# The real arm_r_controller is a JointTrajectoryController over exactly [arm_r_joint1..7, gripper_r_joint1] with
# position commands (ai_worker ffw_sg2_follower_ai_hardware_controller.yaml:50-66), the same columns, in the same
# order, as trajectory.json's joint_position rows -- so the plan goes over unchanged, one point per row at the
# trajectory's fps. The gripper runs current-based position control (Operating Mode 5,
# ffw_sg2_follower.ros2_control.xacro:338): the closed angle is commanded and its current limit bounds the squeeze.
#
#   ROS 2 on the robot:  python3 tools/aiw_ros_execute.py <trajectory.json>            (prints, sends nothing)
#                        python3 tools/aiw_ros_execute.py <trajectory.json> --send
#
# Refuses to send when the robot is not where the plan starts (more than START_TOL on any joint): the plan was made
# from the joints captured with the picture, and a robot that has moved since would jump to the first point.
#
# Sent in two goals: up to the end of the hold after the gripper closes, then the rest. In between the gripper's own
# joint is read: a gripper that closed all the way (within MISS_TOL of the close command) has nothing between its
# fingers -- the object was pushed or missed -- so the arm goes back the way it came with the fingers open and the
# script exits 3: capture and plan again from where things now are (tools/aiw_pick_place.sh does, TRIES times).
import argparse
import json
import os

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

SIDE = os.environ.get("SIDE", "r")
JOINTS = [f"arm_{SIDE}_joint{i}" for i in range(1, 8)] + [f"gripper_{SIDE}_joint1"]
ACTION = f"/arm_{SIDE}_controller/follow_joint_trajectory"     # ffw_sg2_follower_initial_positions.yaml action_topic
START_TOL = 0.05                                          # rad
MISS_TOL = 0.03                                           # rad of gripper_r_joint1 short of the close command
# arm_r_joint1..7, gripper_r_joint1 limits from ffw_description/urdf/ffw_sg2_follower.urdf (narrower than the spec sheet's)
LIMITS = [(-3.14, 3.14), (-3.14, 0.0), (-3.14, 3.14), (-2.9361, 1.0786), (-3.14, 3.14), (-1.57, 1.57), (-1.8201, 1.5804),
          (0.0, 1.1)]
if SIDE == "l":                                           # the left arm's joints 2 and 7 are mirrored in the URDF
    LIMITS[1], LIMITS[6] = (0.0, 3.14), (-1.5804, 1.8201)
LIMIT_TOL = 0.01                                          # rad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trajectory")
    ap.add_argument("--send", action="store_true")
    # --slow k: play the same path k times slower (first runs on the real arm); the path itself is unchanged
    ap.add_argument("--slow", type=float, default=1.0)
    # --plain: no pick in this trajectory (tools/aiw_put_in_box.py: carry over the box, open, fold back): every row in
    # one goal, no gripper check; the start is compared on the arm joints only (a gripper holding something stands short
    # of its closed command)
    ap.add_argument("--plain", action="store_true")
    a = ap.parse_args()
    tr = json.load(open(a.trajectory))
    fps = float(tr.get("fps", 60)) / a.slow
    rows = [f["joint_position"][:len(JOINTS)] for f in tr["frames"]]
    print(f"[aiw_ros_execute] {len(rows)} points, {len(rows) / fps:.1f} s, first {['%.3f' % v for v in rows[0]]}")
    bad = [(i, j, v) for i, r in enumerate(rows) for j, v, (lo, hi) in zip(JOINTS, r, LIMITS)
           if not lo - LIMIT_TOL <= v <= hi + LIMIT_TOL]
    if bad:
        raise SystemExit(f"[aiw_ros_execute] {len(bad)} values outside the joint limits, first: row {bad[0][0]} "
                         f"{bad[0][1]} = {bad[0][2]:.3f}; not sending")
    rclpy.init()
    node = Node("aiw_execute")
    cur = {}
    node.create_subscription(JointState, "/joint_states", lambda m: cur.update(zip(m.name, m.position)), 10)
    while not all(j in cur for j in JOINTS):
        rclpy.spin_once(node, timeout_sec=0.1)
    off = {j: abs(cur[j] - v) for j, v in list(zip(JOINTS, rows[0]))[:7 if a.plain else 8]}
    worst = max(off, key=off.get)
    print(f"[aiw_ros_execute] largest start offset {worst} {off[worst]:.3f} rad")
    if off[worst] > START_TOL:
        raise SystemExit(f"[aiw_ros_execute] robot is not at the plan's start ({worst} off by {off[worst]:.3f} rad); "
                         "capture and plan again")
    if not a.send:
        print("[aiw_ros_execute] dry run; add --send to execute"); return
    cl = ActionClient(node, FollowJointTrajectory, ACTION)
    cl.wait_for_server()

    def run(seg, label):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        for i, r in enumerate(seg):
            t = i / fps
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(v) for v in r], time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
        fut = cl.send_goal_async(goal); rclpy.spin_until_future_complete(node, fut)
        res = fut.result().get_result_async(); rclpy.spin_until_future_complete(node, res)
        code = res.result().result.error_code
        print(f"[aiw_ros_execute] {label}: {len(seg)} points, error_code {code}", flush=True)
        if code != 0:          # 12/04: the first goal was aborted (E-stop) and the next one was still sent
            print("[aiw_ros_execute] STOPPED: the controller did not finish that segment; nothing more is sent", flush=True)
            node.destroy_node(); rclpy.shutdown(); raise SystemExit(4)

    if a.plain:
        run(rows, "all rows"); node.destroy_node(); rclpy.shutdown(); return
    g = [r[-1] for r in rows]
    close = max(g)
    i_close = g.index(close)                               # the gripper command reaches closed here
    i_lift = next((i for i in range(i_close, len(rows))   # and the arm moves again (the lift) here
                   if max(abs(x - y) for x, y in zip(rows[i][:7], rows[i_close][:7])) > 1e-4), len(rows))
    run(rows[:i_lift], "approach + close + hold")
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    grip = cur[f"gripper_{SIDE}_joint1"]
    print(f"[aiw_ros_execute] gripper_{SIDE}_joint1 {grip:.3f} rad after closing to {close:.3f}", flush=True)
    if grip < 0.05:            # still open: the close command never took effect, so this is not "holding"
        print("[aiw_ros_execute] STOPPED: the gripper did not close; nothing more is sent", flush=True)
        node.destroy_node(); rclpy.shutdown(); raise SystemExit(4)
    if grip > close - MISS_TOL:
        back = [list(r[:7]) + [g[0]] for r in rows[:i_lift][::-1]]
        back = [list(rows[i_lift - 1][:7]) + [g[0]]] * max(1, int(fps * 0.7)) + back   # open first, then back out
        run(back, "missed -- open and back out")
        print("[aiw_ros_execute] MISSED: nothing between the fingers; capture and plan again", flush=True)
        node.destroy_node(); rclpy.shutdown()
        raise SystemExit(3)
    print("[aiw_ros_execute] holding it", flush=True)
    run(rows[i_lift - 1:], "lift and the rest")
    node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
