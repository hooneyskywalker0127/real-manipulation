# The Isaac Sim AI Worker as a ROS 2 robot: the same topics and actions the real robot's bringup gives, so the
# pipeline's ROS 2 ends (aiw_ros_pose / aiw_ros_capture / aiw_ros_execute) run unchanged against the simulator.
#
#   Isaac (env_isaaclab, tools/aiw_isaac.py robot)  <-- localhost socket -->  this node (system python3, ROS 2 Jazzy)
#
# Isaac's own python cannot load control_msgs (its bundled rclpy has none), so the ROS side lives here, the way
# ai_worker splits hardware (ros2_control) from the nodes that talk to it:
#   /zed/zed_node/left/image_rect_color  bgra8  \   ZED wrapper names and encodings (ai_worker camera_zed.launch.py
#   /zed/zed_node/depth/depth_registered 32FC1   >  node 'zed_node' in namespace 'zed'; common_stereo.yaml
#   /zed/zed_node/left/camera_info              /   openni_depth_mode false = 32-bit float metres)
#   /joint_states                                   joint_state_broadcaster
#   /{arm_l,arm_r,head,lift}_controller/follow_joint_trajectory   JointTrajectoryController actions
#                                                   (ffw_sg2_follower_ai_hardware_controller.yaml)
#   navigation (Isaac in drive mode; docs/isaac_nav2_design.md), what ffw_navigation's Nav2 reads and writes:
#   /scan (both lidars merged, tools/aiw_scan_merge.py)  /odom + TF odom->base_link  /clock   out;   /cmd_vel   in
#   Once Isaac sends "clock", every stamp is its simulated time (Nav2 runs with use_sim_time:=true).
# Every goal and every image it serves is logged to <out>/ros_events.jsonl for the video.
#
#   python3 tools/aiw_sim_ros.py <out_dir> [--port 6017]
import argparse
import json
import math
import os
import threading
import time
from multiprocessing.connection import Client

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster

import aiw_scan_merge as sm

NS = "/zed/zed_node"
CONTROLLERS = ("arm_l_controller", "arm_r_controller", "head_controller", "lift_controller")
AUTH = b"aiw-sim"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--port", type=int, default=6017)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    events = open(os.path.join(a.out, "ros_events.jsonl"), "a")
    lock = threading.Lock()
    t0 = time.time()

    def log(kind, **kw):
        with lock:
            events.write(json.dumps({"t": round(time.time() - t0, 3), "kind": kind, **kw}) + "\n"); events.flush()

    for _ in range(600):                                      # Isaac takes a while to open the scene
        try:
            conn = Client(("127.0.0.1", a.port), authkey=AUTH); break
        except ConnectionRefusedError:
            time.sleep(0.5)
    else:
        raise SystemExit("[aiw_sim_ros] Isaac did not open the socket")
    send_lock = threading.Lock()
    done = {c: threading.Event() for c in CONTROLLERS}

    rclpy.init()
    node = Node("aiw_sim_robot")
    pub_rgb = node.create_publisher(Image, f"{NS}/left/image_rect_color", 2)
    pub_dep = node.create_publisher(Image, f"{NS}/depth/depth_registered", 2)
    pub_inf = node.create_publisher(CameraInfo, f"{NS}/left/camera_info", 2)
    pub_js = node.create_publisher(JointState, "/joint_states", 10)
    pub_scan = node.create_publisher(LaserScan, "/scan", 5)
    pub_odom = node.create_publisher(Odometry, "/odom", 10)
    pub_clock = node.create_publisher(Clock, "/clock", 10)
    tf_pub = TransformBroadcaster(node)
    sim_t = [None]                                            # Isaac's simulated time once it sends "clock"

    def on_cmd_vel(m):                                        # Nav2 (collision_monitor) -> Isaac
        with send_lock:
            conn.send(("vel", m.linear.x, m.linear.y, m.angular.z))
    node.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 10)

    def reader():                                             # Isaac -> ROS
        n_img = 0
        while True:
            try:
                msg = conn.recv()
            except EOFError:
                log("isaac_closed"); os._exit(0)
            stamp = node.get_clock().now().to_msg() if sim_t[0] is None else Time(
                sec=int(sim_t[0]), nanosec=int((sim_t[0] % 1) * 1e9))
            if msg[0] == "clock":
                sim_t[0] = float(msg[1])
                pub_clock.publish(Clock(clock=Time(sec=int(sim_t[0]), nanosec=int((sim_t[0] % 1) * 1e9))))
            elif msg[0] == "scan":                            # [((mx, my, myaw), azimuth[], range[]), ...] per lidar
                s = LaserScan(); s.header.stamp = stamp; s.header.frame_id = "base_link"
                s.angle_min, s.angle_max, s.angle_increment = sm.ANGLE_MIN, sm.ANGLE_MIN + sm.N_BINS * sm.INCREMENT, sm.INCREMENT
                s.scan_time, s.time_increment, s.range_min, s.range_max = 0.1, 0.0, sm.RANGE_MIN, sm.RANGE_MAX
                s.ranges = sm.merge_scans(msg[1]).tolist()
                pub_scan.publish(s)
            elif msg[0] == "odom":                            # x, y, yaw of base_link from where it started; vx, vy, wz in base_link
                x, y, yaw, vx, vy, wz = (float(v) for v in msg[1:])
                qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
                o = Odometry(); o.header.stamp = stamp; o.header.frame_id = "odom"; o.child_frame_id = "base_link"
                o.pose.pose.position.x, o.pose.pose.position.y = x, y
                o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
                o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = vx, vy, wz
                pub_odom.publish(o)
                t = TransformStamped(); t.header = o.header; t.child_frame_id = "base_link"
                t.transform.translation.x, t.transform.translation.y = x, y
                t.transform.rotation.z, t.transform.rotation.w = qz, qw
                tf_pub.sendTransform(t)
            elif msg[0] == "js":
                j = JointState(); j.header.stamp = stamp; j.name = msg[1]; j.position = [float(v) for v in msg[2]]
                pub_js.publish(j)
            elif msg[0] == "img":
                rgb, depth, K = msg[1], msg[2], msg[3]
                h, w = depth.shape
                m = Image(); m.header.stamp = stamp; m.header.frame_id = "zed_left_camera_optical_frame"
                m.height, m.width, m.encoding, m.step = h, w, "bgra8", w * 4
                m.data = np.concatenate([rgb[..., ::-1], np.full((h, w, 1), 255, np.uint8)], -1).tobytes()
                d = Image(); d.header = m.header; d.height, d.width, d.encoding, d.step = h, w, "32FC1", w * 4
                d.data = depth.astype(np.float32).tobytes()
                c = CameraInfo(); c.header = m.header; c.width, c.height = w, h; c.k = [float(v) for v in np.ravel(K)]
                pub_rgb.publish(m); pub_dep.publish(d); pub_inf.publish(c)
                n_img += 1
                if n_img == 1 or n_img % 50 == 0:
                    log("zed_published", n=n_img, size=[w, h])
            elif msg[0] == "done":
                log("goal_done", controller=msg[1]); done[msg[1]].set()

    threading.Thread(target=reader, daemon=True).start()

    def make_execute(ctrl):
        def execute(gh):
            tr = gh.request.trajectory
            times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in tr.points]
            log("goal_received", controller=ctrl, points=len(tr.points), joints=list(tr.joint_names),
                duration=round(times[-1], 2))
            done[ctrl].clear()
            with send_lock:
                conn.send(("traj", ctrl, list(tr.joint_names), times, [list(p.positions) for p in tr.points]))
            done[ctrl].wait()
            gh.succeed()
            r = FollowJointTrajectory.Result(); r.error_code = 0
            return r
        return execute

    group = ReentrantCallbackGroup()
    servers = [ActionServer(node, FollowJointTrajectory, f"/{c}/follow_joint_trajectory", make_execute(c),
                            callback_group=group) for c in CONTROLLERS]
    log("ros_up", topics=[f"{NS}/left/image_rect_color", f"{NS}/depth/depth_registered", f"{NS}/left/camera_info",
                          "/joint_states"], actions=[f"/{c}/follow_joint_trajectory" for c in CONTROLLERS],
        rmw=os.environ.get("RMW_IMPLEMENTATION", "default"), domain=os.environ.get("ROS_DOMAIN_ID", "0"))
    print("[aiw_sim_ros] up", flush=True)
    ex = MultiThreadedExecutor(); ex.add_node(node)
    try:
        ex.spin()
    finally:
        _ = servers


if __name__ == "__main__":
    main()
