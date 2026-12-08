import rclpy, sys
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
T = {"head": "/zed/zed_node/left/image_rect_color/compressed",
     "wl": "/camera_left/camera_left/color/image_rect_raw/compressed",
     "wr": "/camera_right/camera_right/color/image_rect_raw/compressed"}
rclpy.init(); n = Node("snap"); got = {}
for k, t in T.items():
    n.create_subscription(CompressedImage, t, lambda m, k=k: got.setdefault(k, bytes(m.data)), 1)
import time; t0 = time.time()
while len(got) < 3 and time.time() - t0 < 20: rclpy.spin_once(n, timeout_sec=0.5)
for k, b in got.items(): open(f"/workspace/aiw/snap_{k}.jpg", "wb").write(b)
print(list(got))
