# Real AI Worker: one head-camera frame, written as the same four files tools/aiw_isaac.py capture writes
# (rgb.png, depth.npy, camera_info.json, joints.json), so everything after it is the same code as in Isaac.
#
#   ROS 2 on the robot:  python3 tools/aiw_ros_capture.py <out_dir> [--ns /zed/zed_node]
#
# Needs the ZED running WITH depth: ai_worker's common_stereo.yaml ships depth.depth_mode 'NONE' (line 68), which
# publishes no depth at all. Launch the head camera with a depth mode (ZED SDK: PERFORMANCE / QUALITY / ULTRA /
# NEURAL), e.g. ros2 launch ffw_bringup camera_zed.launch.py ... with a params override setting depth.depth_mode.
# Topics follow zed_wrapper's layout /<namespace>/<node_name>/...: ai_worker's camera_zed.launch.py leaves the
# namespace to the camera name 'zed' and the node name at its default 'zed_node' (lines 119-131, 305-333), hence
# /zed/zed_node. Check with `ros2 topic list` once. Depth on: config/zed_depth.yaml.
import argparse
import json
import os

import numpy as np
import rclpy
from PIL import Image
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, JointState
from sensor_msgs.msg import Image as RosImage


def to_np(msg):
    if msg.encoding == "32FC1":
        return np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width).copy()
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    return a[..., [2, 1, 0]].copy() if msg.encoding.lower().startswith("bgr") else a[..., :3].copy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--ns", default="/zed/zed_node")
    a = ap.parse_args()
    rclpy.init()
    node = Node("aiw_capture")
    got = {}
    for key, typ, topic in (("rgb", RosImage, f"{a.ns}/left/image_rect_color"),
                            ("depth", RosImage, f"{a.ns}/depth/depth_registered"),
                            ("info", CameraInfo, f"{a.ns}/left/camera_info"),
                            ("joints", JointState, "/joint_states")):
        node.create_subscription(typ, topic, lambda m, k=key: got.setdefault(k, m), 10)
    t0 = node.get_clock().now()
    while len(got) < 4:
        rclpy.spin_once(node, timeout_sec=0.1)
        if (node.get_clock().now() - t0).nanoseconds > 120e9:
            raise SystemExit(f"[aiw_ros_capture] timed out; got {sorted(got)} -- check the topic names and depth_mode")
    os.makedirs(a.out, exist_ok=True)
    rgb, depth = to_np(got["rgb"]), to_np(got["depth"])
    assert rgb.shape[:2] == depth.shape, (rgb.shape, depth.shape)   # depth_registered is on the left image's pixels
    depth[~np.isfinite(depth)] = 0.0
    Image.fromarray(rgb).save(os.path.join(a.out, "rgb.png"))
    np.save(os.path.join(a.out, "depth.npy"), depth)
    K = np.asarray(got["info"].k, float).reshape(3, 3)
    json.dump({"K": K.tolist(), "width": got["info"].width, "height": got["info"].height},
              open(os.path.join(a.out, "camera_info.json"), "w"))
    js = got["joints"]
    json.dump(dict(zip(js.name, map(float, js.position))), open(os.path.join(a.out, "joints.json"), "w"), indent=1)
    print(f"[aiw_ros_capture] {a.out}: {rgb.shape[1]}x{rgb.shape[0]}, depth {depth[depth > 0].min():.2f}.."
          f"{depth.max():.2f} m, {len(js.name)} joints")
    node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
