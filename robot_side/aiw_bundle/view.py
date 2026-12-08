# Latest head-camera frame (ZED left, already JPEG on the compressed topic) -> /workspace/aiw/view/latest.jpg. Read-only.
import os, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

OUT = "/workspace/aiw/view/latest.jpg"


class V(Node):
    def __init__(self):
        super().__init__("aiw_view")
        self.create_subscription(CompressedImage, "/zed/zed_node/left/image_rect_color/compressed", self.cb, qos_profile_sensor_data)

    def cb(self, m):
        with open(OUT + ".tmp", "wb") as f:
            f.write(bytes(m.data))
        os.replace(OUT + ".tmp", OUT)


rclpy.init()
rclpy.spin(V())
