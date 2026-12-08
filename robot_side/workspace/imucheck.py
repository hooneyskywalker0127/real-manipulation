import rclpy, time, numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import Imu
import tf2_ros
rclpy.init(); n = Node('imuchk'); buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
acc = []; qs = []; fid = [None]
def cb(m):
    acc.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]); fid[0] = m.header.frame_id
    qs.append([m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w])
n.create_subscription(Imu, '/zed/zed_node/imu/data_raw', cb, Q)
t = time.time()
while time.time() - t < 6: rclpy.spin_once(n, timeout_sec=0.1)
a = np.mean(acc[-100:], axis=0); print("imu frame", fid[0], "n", len(acc), "mean accel", np.round(a, 3), "|a|=%.3f" % np.linalg.norm(a))
up_imu = a / np.linalg.norm(a)                        # accelerometer reads +g opposite to gravity = up (at rest)
tr = buf.lookup_transform('base_link', 'zedm_left_camera_frame', rclpy.time.Time(), rclpy.duration.Duration(seconds=3))
q = tr.transform.rotation; x, y, z, w = q.x, q.y, q.z, q.w
R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
up_base = R @ up_imu
print("up vector in base_link (should be 0,0,1):", np.round(up_base, 4))
print("tilt about y (pitch) %.2f deg, about x (roll) %.2f deg, total %.2f deg" % (np.degrees(np.arctan2(up_base[0], up_base[2])), np.degrees(np.arctan2(up_base[1], up_base[2])), np.degrees(np.arccos(up_base[2]))))
print("head tf pos", np.round([tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z], 3))
