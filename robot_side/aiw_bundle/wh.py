import rclpy, math
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init(); n = Node("wh"); out = {}
n.create_subscription(JointState, "/joint_states", lambda m: out.update(zip(m.name, zip(m.position, m.velocity))), 10)
for _ in range(30): rclpy.spin_once(n, timeout_sec=0.1)
for k, (p, v) in sorted(out.items()):
    if any(s in k for s in ("steer", "wheel", "swerve", "drive")): print(f"{k:34s} pos {p:8.3f} rad ({math.degrees(p):7.1f} deg) vel {v:7.3f}")
print("joints seen:", len(out))
