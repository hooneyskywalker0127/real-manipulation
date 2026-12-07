# Real AI Worker: put the body in the pose the pipeline was built for, before the picture is taken.
# ai_worker's follower bringup ends at its 'home' pose -- every arm/head/lift joint 0 (init_position, ffw_bringup
# config/ffw_sg2_rev1_follower/ffw_sg2_follower_initial_positions.yaml): arms hanging, head level, lift up. The task
# scene starts from ROBOTIS's own pick-place pose instead (scenes/warehouse_ffw_sg2_task.usda, from cyclo_lab
# ffw_sg2/joint_pos_env_cfg.py:64-67): both arms joint1 0.75 rad / joint4 -2.30 rad (forearms up, out of the desk's
# way), head_joint1 0.549 rad (tilted down at the work), lift -0.20 m. Sent through the same controllers and action
# topics ROBOTIS's joint_trajectory_executor uses, with its durations (5 s per group, 10 s for the lift).
#
#   ROS 2 on the robot:  python3 tools/aiw_ros_pose.py          (prints, sends nothing)
#                        python3 tools/aiw_ros_pose.py --send
#
# Order: arms first, with the lift still up and the hands above the desk; then the head; the lift goes down last.
# Do it with the robot clear of the desk the first time.
import argparse

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = lambda s: [f"arm_{s}_joint{i}" for i in range(1, 8)] + [f"gripper_{s}_joint1"]
UP = [0.75, 0.0, 0.0, -2.30, 0.0, 0.0, 0.0, 0.0]
STEPS = [("arm_l_controller", ARM("l"), UP, 5.0),
         ("arm_r_controller", ARM("r"), UP, 5.0),
         ("head_controller", ["head_joint1", "head_joint2"], [0.549, 0.0], 5.0),
         ("lift_controller", ["lift_joint"], [-0.20], 10.0)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--send", action="store_true")
    a = ap.parse_args()
    for ctrl, joints, q, t in STEPS:
        print(f"[aiw_ros_pose] {ctrl}: {dict(zip(joints, q))} in {t:.0f} s")
    if not a.send:
        print("[aiw_ros_pose] dry run; add --send to move"); return
    rclpy.init()
    node = Node("aiw_pose")
    for ctrl, joints, q, t in STEPS:
        cl = ActionClient(node, FollowJointTrajectory, f"/{ctrl}/follow_joint_trajectory")
        if not cl.wait_for_server(timeout_sec=10.0):
            raise SystemExit(f"[aiw_ros_pose] /{ctrl}/follow_joint_trajectory not up -- is the follower bringup running?")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        goal.trajectory.points = [JointTrajectoryPoint(positions=q, time_from_start=Duration(sec=int(t)))]
        fut = cl.send_goal_async(goal); rclpy.spin_until_future_complete(node, fut)
        if not fut.result().accepted:
            raise SystemExit(f"[aiw_ros_pose] {ctrl} rejected the goal")
        res = fut.result().get_result_async(); rclpy.spin_until_future_complete(node, res)
        print(f"[aiw_ros_pose] {ctrl} done: error_code {res.result().result.error_code}", flush=True)
    node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
