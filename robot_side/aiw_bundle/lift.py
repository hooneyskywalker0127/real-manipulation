import sys, rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint
z = float(sys.argv[1]); assert -0.23 < z <= 0.0, "lift must stay above -0.23"
rclpy.init(); n = Node("lift_move")
cl = ActionClient(n, FollowJointTrajectory, "/lift_controller/follow_joint_trajectory")
assert cl.wait_for_server(timeout_sec=10.0), "lift_controller not up"
g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = ["lift_joint"]
g.trajectory.points = [JointTrajectoryPoint(positions=[z], time_from_start=Duration(sec=10))]
f = cl.send_goal_async(g); rclpy.spin_until_future_complete(n, f)
assert f.result().accepted, "rejected"
r = f.result().get_result_async(); rclpy.spin_until_future_complete(n, r)
print("done, error_code", r.result().result.error_code)
