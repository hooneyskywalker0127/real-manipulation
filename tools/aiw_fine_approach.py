#!/usr/bin/env python3
# Fine approach in front of the object, from what the camera sees (not from the map).
#
#   Nav2 (tools/fetch_nav.py) stops within 0.25 m / 14 deg of its goal and the scene graph is only a reference.
#   So at the approach pose: one ZED frame -> C-RADIO finds the words' object (find_by_text, no reach limit) ->
#   its centre in base_link (x forward, y left) -> turn until the body centre line points at it, then creep
#   forward/back until it is TX in front.  Repeat 3 times.  Nothing but /cmd_vel is published: no arm, no lift.
#
#   python3 tools/aiw_fine_approach.py "yellow-lidded container" --run work/aiw/fine1 [--tx 0.5] [--ty 0.0] [--no-move]
#   Needs ROS 2 Jazzy in this python (zenoh client config in ZENOH_SESSION_CONFIG_URI) and the conda pythons below.
# Safety: speeds <= 0.06 m/s and 0.2 rad/s, at most 0.4 m of travel in total, stops when the lidar sees something
# closer than the footprint + 0.12 m in the direction of motion, and always ends with zero velocity.
import argparse
import math
import os
import re
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import tf2_ros

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GG = os.environ.get("GG", "/home/sehoon/miniconda3/envs/graspgenx/bin/python")
GGX = os.environ.get("GGX", "/home/sehoon/Projects/GraspGenX")
G1 = os.environ.get("G1", "/home/sehoon/Documents/GitHub/g1-factory-tidy")
FRONT, REAR, MARGIN = 0.22, 0.40, 0.12            # footprint extents in base_link (m), clearance to keep
V_MAX, W_MAX, TRAVEL_MAX = 0.06, 0.2, 0.4


def sh(cmd, env=None):
    e = dict(os.environ, **(env or {}))
    return subprocess.run(cmd, capture_output=True, text=True, env=e).stdout


def see(query, cap):
    """capture + prepare + find. Returns (x, y, z) of the object in base_link, or None."""
    print(sh([sys.executable, f"{R}/tools/aiw_ros_capture.py", cap, "--ns", "/zed/zed_node"]).strip().splitlines()[-1:])
    sh([GG, f"{R}/tools/aiw_prepare_capture.py", cap], {"CUDA_VISIBLE_DEVICES": ""})
    out = sh([GG, f"{G1}/grasp/find_by_text.py", cap, query, "--on", "table", "--label", "obj_fine", "--pad-px", "10",
              "--min-px", "60"], {"GGX": GGX})
    m = re.search(r"FOUND obj_fine (\d+) (\S+) (\S+) (\S+)", out)
    if not m:
        print("  not found"); return None
    n, x, y, z = int(m.group(1)), float(m.group(2)), float(m.group(3)), float(m.group(4))
    print(f"  found {n} px at base_link x {x:.2f} (forward) y {y:+.2f} (left) z {z:.2f}")
    return x, y, z


class Drive(Node):
    def __init__(self):
        super().__init__("fine_approach")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.scan = None
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        self.travel = 0.0
        self.buf = tf2_ros.Buffer(); tf2_ros.TransformListener(self.buf, self)

    def clear(self, forward):
        """Free distance (m) in the direction of motion, from the footprint edge."""
        if self.scan is None:
            return 0.0
        s = self.scan; r = np.array(s.ranges); a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ahead = a if forward else (a + math.pi + math.pi) % (2 * math.pi) - math.pi
        m = np.isfinite(r) & (r > 0.05) & (np.abs(ahead) < math.radians(35))
        d = (r * np.cos(ahead))[m] if m.any() else np.array([9.0])
        return float(d.min()) - (FRONT if forward else REAR)

    def run(self, vx, wz, seconds):
        t0 = time.time(); msg = Twist(); msg.linear.x, msg.angular.z = vx, wz
        while time.time() - t0 < seconds:
            if vx and self.clear(vx > 0) < MARGIN:
                print("  STOP: something within %.2f m ahead" % self.clear(vx > 0)); break
            self.pub.publish(msg); rclpy.spin_once(self, timeout_sec=0.05)
        self.pub.publish(Twist())
        self.travel += abs(vx) * (time.time() - t0)

    def settle(self, sec=1.5):
        t0 = time.time()
        while time.time() - t0 < sec:
            self.pub.publish(Twist()); rclpy.spin_once(self, timeout_sec=0.05)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("query"); ap.add_argument("--run", required=True)
    ap.add_argument("--tx", type=float, default=0.5, help="object forward distance from base_link (m)")
    ap.add_argument("--ty", type=float, default=0.0, help="object lateral position, + left (0 = body centre line)")
    ap.add_argument("--no-move", action="store_true"); ap.add_argument("--locate", action="store_true", help="only look: print OBJ_MAP x y z (map frame) and exit"); ap.add_argument("--rounds", type=int, default=3)
    a = ap.parse_args(); cap = os.path.join(a.run, "capture_fine"); os.makedirs(cap, exist_ok=True)
    rclpy.init(); d = Drive()
    for _ in range(20): rclpy.spin_once(d, timeout_sec=0.1)
    ok = False
    if a.locate:                                   # one look, object position in the MAP frame, no motion at all
        p = see(a.query, cap)
        if p is None or not (0.2 < p[0] < 3.5):
            print("LOCATE FAILED"); sys.exit(1)
        for _ in range(30): rclpy.spin_once(d, timeout_sec=0.1)     # the capture took a while: refill the TF buffer
        T = d.buf.lookup_transform("map", "base_link", rclpy.time.Time()); q = T.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)); t = T.transform.translation
        mx = t.x + p[0] * math.cos(yaw) - p[1] * math.sin(yaw); my = t.y + p[0] * math.sin(yaw) + p[1] * math.cos(yaw)
        print("OBJ_MAP %.3f %.3f %.3f" % (mx, my, p[2])); sys.exit(0)
    try:
        for rnd in range(a.rounds + 1):              # the last round only looks
            print(f"look {rnd + 1}/{a.rounds + 1}")
            p = see(a.query, cap)
            if p is None:
                print("  object not seen: not moving"); break
            x, y, _z = p
            if not (0.3 < x < 2.2 and abs(y) < 1.5):
                print("  object outside the creep window (x 0.3..2.2, |y| < 1.5): not moving"); break
            bearing = math.atan2(y - a.ty, x)
            ex = x - a.tx
            print(f"  bearing {math.degrees(bearing):+.0f} deg, distance error {ex:+.2f} m")
            if abs(bearing) < math.radians(3) and abs(ex) < 0.04:
                print("  aligned"); ok = True; break
            if rnd == a.rounds:
                print("  rounds used up"); break
            if a.no_move:
                print("  --no-move: would turn %.0f deg, then move %.2f m" % (math.degrees(bearing), ex)); break
            if abs(bearing) >= math.radians(3):
                w = max(0.05, min(W_MAX, 0.6 * abs(bearing))) * math.copysign(1, bearing)
                d.run(0.0, w, abs(bearing) / abs(w) * 0.9)          # 90 %: stop short, the next frame corrects
                d.settle()
            if abs(ex) >= 0.04 and d.travel + abs(ex) <= TRAVEL_MAX:
                v = max(0.03, min(V_MAX, 0.5 * abs(ex))) * math.copysign(1, ex)
                d.run(v, 0.0, abs(ex) / abs(v) * 0.9); d.settle()
            elif abs(ex) >= 0.04:
                print("  travel limit %.2f m reached" % TRAVEL_MAX); break
    finally:
        d.pub.publish(Twist()); d.settle(0.5); rclpy.shutdown()
    print("ALIGNED" if ok else "NOT ALIGNED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
