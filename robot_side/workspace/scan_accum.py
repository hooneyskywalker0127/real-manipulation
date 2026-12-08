# Read-only: accumulate /scan endpoints in the map frame + robot path. Publishes nothing.
import rclpy, time, math, numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import tf2_ros
class A(Node):
    def __init__(s):
        super().__init__('scan_accum'); s.buf = tf2_ros.Buffer(); tf2_ros.TransformListener(s.buf, s)
        s.cells = {}; s.path = []; s.n = 0; s.last = 0
        s.create_subscription(LaserScan, '/scan', s.cb, qos_profile_sensor_data)
    def cb(s, m):
        try: T = s.buf.lookup_transform('map', m.header.frame_id, rclpy.time.Time())
        except Exception: return
        q = T.transform.rotation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        tx, ty = T.transform.translation.x, T.transform.translation.y
        r = np.array(m.ranges); a = m.angle_min + np.arange(len(r))*m.angle_increment
        ok = np.isfinite(r) & (r > 0.3) & (r < 8); r, a = r[ok], a[ok]
        x = tx + r*np.cos(a+yaw); y = ty + r*np.sin(a+yaw)
        for c in set(zip((x/0.025).astype(int), (y/0.025).astype(int))): s.cells[c] = s.cells.get(c, 0) + 1
        s.path.append((time.time(), tx, ty, yaw)); s.n += 1
        if time.time()-s.last > 5:
            s.last = time.time(); k = np.array(list(s.cells.keys()))*0.025; v = np.array(list(s.cells.values()))
            np.savez('/workspace/scan_accum.npz', pts=k, hits=v, path=np.array(s.path))
rclpy.init(); rclpy.spin(A())
