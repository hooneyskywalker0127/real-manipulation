import math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node("scan_near")
got = []
n.create_subscription(LaserScan, "/scan", lambda m: got.append(m), qos_profile_sensor_data)
while not got: rclpy.spin_once(n, timeout_sec=1.0)
m = got[0]; pts = []
for i, r in enumerate(m.ranges):
    if m.range_min < r < 0.8:
        a = m.angle_min + i * m.angle_increment
        pts.append((round(r, 2), round(math.degrees(a)), round(r * math.cos(a), 2), round(r * math.sin(a), 2)))
print("frame", m.header.frame_id, "n_beams", len(m.ranges), "range_min", m.range_min, "points < 0.8 m:", len(pts))
for p in pts[:25]: print("r=%.2f angle=%d deg  x=%.2f y=%.2f" % p)
if pts:
    xs = [p[2] for p in pts]; ys = [p[3] for p in pts]; print("x range", min(xs), max(xs), "y range", min(ys), max(ys))
