# What Nav2 saw and decided while the robot drove, as one line of JSON per 0.1 s, for tools/aiw_nav_video.py:
# the robot's pose in the map (TF map -> base_link, AMCL), the merged /scan, the global plan (/plan, NavFn), the local
# costmap (/local_costmap/costmap, inflation and the obstacles the scan added; a window in the odom frame, so map -> odom too)
# and the commanded velocity. Times are the
# simulated clock's (use_sim_time), so they line up with the frames Isaac wrote.
#
#   ROS 2:  python3 tools/aiw_nav_record.py OUT.jsonl            until Ctrl+C / SIGTERM
import json
import math
import signal
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init(args=sys.argv)
    node = Node("aiw_nav_record", parameter_overrides=[Parameter("use_sim_time", value=True)])
    out = open(sys.argv[1], "w")
    last = {"scan": None, "plan": None, "cm": None, "vel": [0.0, 0.0, 0.0]}
    new = {"plan": False, "cm": False}
    buf = Buffer(); TransformListener(buf, node)

    def on_scan(m):
        last["scan"] = [round(r, 2) if math.isfinite(r) else 0.0 for r in m.ranges], m.angle_min, m.angle_increment
    def on_plan(m):
        last["plan"] = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in m.poses]; new["plan"] = True
    def on_cm(m):
        i = m.info
        last["cm"] = {"ox": i.origin.position.x, "oy": i.origin.position.y, "res": i.resolution, "w": i.width, "h": i.height,
                      "data": list(m.data)}; new["cm"] = True
    def on_vel(m):
        last["vel"] = [m.linear.x, m.linear.y, m.angular.z]
    node.create_subscription(LaserScan, "/scan", on_scan, 5)
    node.create_subscription(Path, "/plan", on_plan, 5)
    node.create_subscription(OccupancyGrid, "/local_costmap/costmap", on_cm, 1)
    node.create_subscription(Twist, "/cmd_vel", on_vel, 5)

    def tick():
        try:
            tf = buf.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return
        q = tf.transform.rotation
        try:                                                  # the local costmap is a window in the odom frame
            mo = buf.lookup_transform("map", "odom", rclpy.time.Time()).transform
            mo = [round(mo.translation.x, 3), round(mo.translation.y, 3), round(2 * math.atan2(mo.rotation.z, mo.rotation.w), 4)]
        except Exception:
            mo = [0.0, 0.0, 0.0]
        row = {"t": round(node.get_clock().now().nanoseconds * 1e-9, 3),
               "pose": [round(tf.transform.translation.x, 3), round(tf.transform.translation.y, 3),
                        round(2 * math.atan2(q.z, q.w), 3)], "vel": [round(v, 3) for v in last["vel"]], "mo": mo}
        if last["scan"]:
            row["scan"] = last["scan"]
        for k in ("plan", "cm"):
            if new[k]:
                row[k] = last[k]; new[k] = False
        out.write(json.dumps(row) + "\n"); out.flush()
    node.create_timer(0.1, tick)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
