import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init(); n = Node("ls2"); m = []
n.create_subscription(JointState, "/joint_states", lambda x: m.append(x), 10)
while not m: rclpy.spin_once(n, timeout_sec=1.0)
x = m[0]
for k in ["arm_r_joint%d" % i for i in range(1, 8)] + ["gripper_r_joint1", "lift_joint", "head_joint1"]:
    print(k, round(x.position[x.name.index(k)], 3))
