import sys, rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint
a = float(sys.argv[1]); assert 0.0 <= a <= 0.8, "head_joint1 0..0.8 rad only"
rclpy.init(); n = Node("head_move")
cl = ActionClient(n, FollowJointTrajectory, "/head_controller/follow_joint_trajectory")
assert cl.wait_for_server(timeout_sec=10.0), "head_controller not up"
g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = ["head_joint1", "head_joint2"]
g.trajectory.points = [JointTrajectoryPoint(positions=[a, 0.0], time_from_start=Duration(sec=5))]
f = cl.send_goal_async(g); rclpy.spin_until_future_complete(n, f)
assert f.result().accepted, "rejected"
r = f.result().get_result_async(); rclpy.spin_until_future_complete(n, r)
print("done, error_code", r.result().result.error_code)
