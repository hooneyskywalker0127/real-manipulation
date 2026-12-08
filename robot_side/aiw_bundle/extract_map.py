import sys, math, numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
# dump /map (every message), robot pose in map (from tf) and /scan at ~15 Hz, from a mapping bag
bag, out = sys.argv[1], sys.argv[2]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=["/map", "/scan", "/tf"]))


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def mul(a, b):                       # (x, y, th) o (x, y, th)
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


map_odom, odom_base = None, None
maps, scans, last_scan_t = [], [], -1
t0 = None
meta = {}
while r.has_next():
    top, data, ts = r.read_next()
    if t0 is None:
        t0 = ts
    t = (ts - t0) / 1e9
    m = deserialize_message(data, get_message(types[top]))
    if top == "/tf":
        for tr in m.transforms:
            p = (tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation))
            if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                map_odom = p
            elif tr.header.frame_id == "odom" and tr.child_frame_id == "base_link":
                odom_base = p
    elif top == "/map":
        i = m.info
        meta = dict(res=i.resolution, w=i.width, h=i.height, ox=i.origin.position.x, oy=i.origin.position.y)
        maps.append((t, np.array(m.data, np.int8).reshape(i.height, i.width), meta))
    elif top == "/scan" and map_odom and odom_base and t - last_scan_t >= 1 / 15:
        last_scan_t = t
        x, y, th = mul(map_odom, odom_base)
        rg = np.array(m.ranges, np.float32)
        scans.append((t, x, y, th, m.angle_min, m.angle_increment, rg))
print("maps", len(maps), "scans", len(scans), "t_end", t, flush=True)
np.savez_compressed(out,
                    map_t=np.array([a[0] for a in maps]), map_data=np.stack([a[1] for a in maps]) if len(set(a[1].shape for a in maps)) == 1 else np.array([a[1] for a in maps], dtype=object),
                    map_meta=np.array([[a[2]["res"], a[2]["w"], a[2]["h"], a[2]["ox"], a[2]["oy"]] for a in maps]),
                    scan_t=np.array([s[0] for s in scans]), scan_pose=np.array([[s[1], s[2], s[3]] for s in scans]),
                    scan_ang=np.array([[s[4], s[5]] for s in scans]),
                    scan_rng=np.array([s[6].astype(np.float16) for s in scans]))
print("saved", out)
