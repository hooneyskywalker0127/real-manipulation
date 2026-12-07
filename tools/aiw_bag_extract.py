# On the robot (container ai_worker): pull out of a fetch run's bag what the explained video needs. Reads files only.
#   python3 aiw_bag_extract.py /workspace/bags/<run> OUT_DIR
# OUT_DIR/frames/%06d.jpg + frames.csv (index, t): the head camera at 10 fps; OUT_DIR/nav.npz: robot pose in the map
# (map->odom and odom->base_link composed), scan, plans, local/global costmap, cmd_vel, right-arm joints; all with
# bag times in seconds.
import os, sys, math, numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
BAG, OUT = sys.argv[1], sys.argv[2]; os.makedirs(OUT + '/frames', exist_ok=True)
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=BAG, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
mo = ob = None; pose = []; scan = []; plan = []; lcm = []; gcm = []; vel = []; js = []; jsl = []; frames = []; last = {}
def due(k, dt, t):
    if t - last.get(k, -1e9) >= dt: last[k] = t; return True
    return False
n = 0
while r.has_next():
    topic, raw, ns = r.read_next(); t = ns * 1e-9
    if topic == '/tf':
        for tr in deserialize_message(raw, types[topic]).transforms:
            p, c = tr.header.frame_id, tr.child_frame_id; v = (tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation))
            if p == 'map' and c == 'odom': mo = v
            elif p == 'odom' and c in ('base_link', 'base_footprint'): ob = v
        if mo and ob and due('pose', 0.1, t):
            c_, s_ = math.cos(mo[2]), math.sin(mo[2]); pose.append((t, mo[0] + c_ * ob[0] - s_ * ob[1], mo[1] + s_ * ob[0] + c_ * ob[1], mo[2] + ob[2]))
    elif topic.endswith('/compressed'):
        if due('img', 0.1, t):
            m = deserialize_message(raw, types[topic]); open('%s/frames/%06d.jpg' % (OUT, len(frames)), 'wb').write(bytes(m.data)); frames.append(t)
    elif topic == '/scan':
        if due('scan', 0.2, t):
            m = deserialize_message(raw, types[topic]); scan.append((t, m.angle_min, m.angle_increment, np.array(m.ranges, np.float32)))
    elif topic == '/plan':
        m = deserialize_message(raw, types[topic]); plan.append((t, np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses], np.float32)))
    elif topic in ('/local_costmap/costmap', '/global_costmap/costmap'):
        if due(topic, 0.5 if 'local' in topic else 5.0, t):
            m = deserialize_message(raw, types[topic]); i = m.info
            (lcm if 'local' in topic else gcm).append((t, i.origin.position.x, i.origin.position.y, i.resolution, np.array(m.data, np.int8).reshape(i.height, i.width)))
    elif topic == '/cmd_vel':
        m = deserialize_message(raw, types[topic]); vel.append((t, m.linear.x, m.angular.z))
    elif topic == '/joint_states':
        if due('js', 0.1, t):
            m = deserialize_message(raw, types[topic]); d = dict(zip(m.name, m.position)); js.append([t] + [d.get('arm_r_joint%d' % k, 0.0) for k in range(1, 8)] + [d.get('gripper_r_joint1', 0.0)]); jsl.append([t] + [d.get('arm_l_joint%d' % k, 0.0) for k in range(1, 8)] + [d.get('gripper_l_joint1', 0.0)])
    n += 1
open(OUT + '/frames.csv', 'w').write(''.join('%d,%.3f\n' % (i, t) for i, t in enumerate(frames)))
obj = lambda L: np.array(L, dtype=object)
np.savez_compressed(OUT + '/nav.npz', pose=np.array(pose), vel=np.array(vel), js=np.array(js), jsl=np.array(jsl), scan=obj(scan), plan=obj(plan), lcm=obj(lcm), gcm=obj(gcm))
print('DONE msgs %d, frames %d, pose %d, scan %d, plan %d, lcm %d, gcm %d, t %.1f..%.1f' % (n, len(frames), len(pose), len(scan), len(plan), len(lcm), len(gcm), pose[0][0] if pose else 0, pose[-1][0] if pose else 0))
