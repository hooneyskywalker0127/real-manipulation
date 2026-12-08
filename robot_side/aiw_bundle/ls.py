import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init(); n = Node("ls")
m = []
n.create_subscription(JointState, "/joint_states", lambda x: m.append(x), 10)
while not m: rclpy.spin_once(n, timeout_sec=1.0)
x = m[0]; print("lift_joint", x.position[x.name.index("lift_joint")])
