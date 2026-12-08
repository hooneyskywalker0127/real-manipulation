# 2D Goal Pose(/goal_pose_disabled) -> planner only (ComputePathToPose). Never sends NavigateToPose/cmd_vel.
import rclpy, math
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose

class P(Node):
    def __init__(s):
        super().__init__('plan_only')
        s.cur = None
        s.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: setattr(s, 'cur', m.pose.pose), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        s.create_subscription(PoseStamped, '/goal_pose_disabled', s.goal, 10)
        s.ac = ActionClient(s, ComputePathToPose, '/compute_path_to_pose')
    def goal(s, g):
        if s.cur is None: return s.get_logger().warn('no amcl_pose yet')
        st = PoseStamped(); st.header.frame_id = 'map'; st.pose = s.cur
        req = ComputePathToPose.Goal(); req.goal = g; req.start = st; req.use_start = True
        s.get_logger().info(f'goal ({g.pose.position.x:.2f},{g.pose.position.y:.2f})')
        s.ac.send_goal_async(req).add_done_callback(s.acc)
    def acc(s, f):
        h = f.result()
        if not h.accepted: return s.get_logger().warn('rejected')
        h.get_result_async().add_done_callback(s.res)
    def res(s, f):
        r = f.result().result; p = r.path.poses
        L = sum(math.dist((a.pose.position.x, a.pose.position.y), (b.pose.position.x, b.pose.position.y)) for a, b in zip(p, p[1:]))
        s.get_logger().info(f'plan: {len(p)} poses, {L:.2f} m, error_code {r.error_code}')
rclpy.init(); rclpy.spin(P())
