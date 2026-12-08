#!/usr/bin/env python3
"""Scene-graph object -> Nav2 approach pose -> (wait) -> return.   No manipulation.
usage: python3 fetch_nav.py "Pringles Can" [--dist 0.5] [--wait 5] [--go]
Without --go it only plans (ComputePathToPose) and never sends a motion goal."""
import argparse, json, math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
import tf2_ros

DSG = '/workspace/scene_graph/dsg_tabletop_inventory.json'

def find_object(name):
    d = json.load(open(DSG)); ls = {i: n for i, n in d['metadata']['labelspaces']['_l2p0']}
    hits = [n['attributes'] for n in d['nodes'] if n['layer'] == 2 and n['partition'] == 0
            and 21 <= n['attributes']['semantic_label'] <= 34 and name.lower() in n['attributes']['name'].lower()]
    return hits

def pose(x, y, yaw):
    p = PoseStamped(); p.header.frame_id = 'map'
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p

class N(Node):
    def __init__(s):
        super().__init__('fetch_nav'); s.buf = tf2_ros.Buffer(); tf2_ros.TransformListener(s.buf, s)
        s.plan = ActionClient(s, ComputePathToPose, '/compute_path_to_pose')
        s.nav = ActionClient(s, NavigateToPose, 'navigate_to_pose')
    def spin(s, sec):
        t = time.time()
        while time.time() - t < sec: rclpy.spin_once(s, timeout_sec=0.05)
    def robot(s):
        s.spin(2); T = s.buf.lookup_transform('map', 'base_link', rclpy.time.Time()); q = T.transform.rotation
        return (T.transform.translation.x, T.transform.translation.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
    def wait(s, fut, to):
        rclpy.spin_until_future_complete(s, fut, timeout_sec=to); return fut.result()
    def compute(s, start, goal):
        g = ComputePathToPose.Goal(); g.use_start = True; g.start = pose(*start); g.goal = pose(*goal)
        h = s.wait(s.plan.send_goal_async(g), 10)
        if not h.accepted: return None
        r = s.wait(h.get_result_async(), 20).result; P = r.path.poses
        if not P: return None
        end = (P[-1].pose.position.x, P[-1].pose.position.y)
        if math.dist(end, goal[:2]) > 0.1: return None          # planner stopped short (tolerance)
        return sum(math.dist((a.pose.position.x, a.pose.position.y), (b.pose.position.x, b.pose.position.y)) for a, b in zip(P, P[1:]))
    def costmap(s):
        """The global costmap after clearing it (static map + what the sensors see now; marks left by earlier drives go)."""
        import subprocess, numpy as np
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        subprocess.run(['ros2', 'service', 'call', '/global_costmap/clear_entirely_global_costmap', 'nav2_msgs/srv/ClearEntireCostmap'], capture_output=True)
        s.spin(4); g = {}
        sub = s.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: g.update(m=m),
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        t = time.time()
        while 'm' not in g and time.time() - t < 10: rclpy.spin_once(s, timeout_sec=0.2)
        s.destroy_subscription(sub); m = g['m']
        s.cm = (np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width), m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)
    def foot_cost(s, x, y, yaw, grow=0.03):
        """Worst costmap value under the base's rectangle (front 0.22, rear 0.40, half-width 0.30 m, grown a little) standing
        at x, y, yaw: 100 = an obstacle cell, -1 = unknown (returned as 100). The planner only looks at the centre cell."""
        import numpy as np
        a, r, ox, oy = s.cm; c, sn = math.cos(yaw), math.sin(yaw); worst = 0
        for fx in np.arange(-0.40 - grow, 0.22 + grow + 1e-6, 0.025):
            for fy in np.arange(-0.30 - grow, 0.30 + grow + 1e-6, 0.025):
                i, j = int((y + sn * fx + c * fy - oy) / r), int((x + c * fx - sn * fy - ox) / r)
                v = a[i, j] if 0 <= i < a.shape[0] and 0 <= j < a.shape[1] else -1
                worst = max(worst, 100 if v < 0 else int(v))
        return worst
    def go(s, goal, label):
        # 12/07: one drive was aborted 0.2 m before its goal because the planner server did not answer a replan request
        # in time (bt_navigator: "Timed out while waiting for action server to acknowledge goal request"), with the
        # robot's computer at load 10. An aborted drive is sent once more; a pose jump is not.
        for attempt in (1, 2):
            r = s.go_once(goal, label)
            if r is not None: return r
            if attempt == 1: print(label, 'aborted by Nav2; sending the goal once more'); s.spin(3)
        return False
    def go_once(s, goal, label):
        g = NavigateToPose.Goal(); g.pose = pose(*goal)
        h = s.wait(s.nav.send_goal_async(g), 10)
        if not h.accepted: print(label, 'goal rejected'); return False
        rf = h.get_result_async(); last = 0; prev = None
        while not rf.done():
            rclpy.spin_once(s, timeout_sec=0.2)
            if time.time() - last > 2:
                last = time.time(); x, y, _ = s.robot(); print('  %s: now (%.2f, %.2f)' % (label, x, y)); sys.stdout.flush()
                # the base does 0.2 m/s: a pose that moved > 1 m between two looks is the estimate jumping (12/04: AMCL
                # went to (9.3, -4.8) mid-drive), not the robot -- stop driving on it
                if prev and math.dist(prev, (x, y)) > 1.0:
                    print(label, 'POSE JUMPED %.1f m: cancelling' % math.dist(prev, (x, y))); s.wait(h.cancel_goal_async(), 5); return False
                prev = (x, y)
        st = rf.result().status; print(label, 'arrived' if st == 4 else 'FAILED status %d' % st); return True if st == 4 else (None if st == 6 else False)

ap = argparse.ArgumentParser(); ap.add_argument('name', nargs='?', default=''); ap.add_argument('--dist', type=float, default=0.5)
ap.add_argument('--wait', type=float, default=5.0); ap.add_argument('--go', action='store_true')
ap.add_argument('--phase', choices=['both', 'go', 'return'], default='both')
ap.add_argument('--ty', type=float, default=0.0, help='object lateral offset in base_link at the goal (+ left)')
ap.add_argument('--obj', type=float, nargs=2, help='object map x y (from the camera) instead of the scene graph')
ap.add_argument('--expect', action='store_true', help='print where the scene graph has the object in base_link now (EXPECT fx fy); no motion')
ap.add_argument('--seen', type=float, nargs=2, metavar=('FX', 'FY'), help='object seen at FX FY in base_link now (camera): use its map position')
ap.add_argument('--stand', type=float, help='pick a grasp stand: object at (--dist, --ty) from the base when the base has closed in from STAND m; '
                'the base rectangle must be clear of obstacle cells at both; prints STAND x y yaw_deg')
ap.add_argument('--avoid', default='', help='--stand: skip stands facing within 25 deg of these yaws (deg, comma separated): stands already tried')
ap.add_argument('--setpose', type=float, nargs=3, metavar=('X', 'Y', 'YAW_DEG'), help='set the AMCL pose (no motion)')
ap.add_argument('--align', type=float, nargs=4, metavar=('FX', 'FY', 'TX', 'TY'), help='object seen at FX FY (base_link) should be at TX TY: turn + short drive')
ap.add_argument('--pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW_DEG'), help='drive to this map pose (a saved grasp spot) instead of an approach pose')
ap.add_argument('--refine', action='store_true', help='second approach: do not overwrite the saved start'); a = ap.parse_args()
START_FILE = '/workspace/fetch_start.json'
if a.phase == 'return':
    rclpy.init(); n = N(); n.nav.wait_for_server(10); st = json.load(open(START_FILE)); print('returning to', st)
    sys.exit(0 if n.go((st['x'], st['y'], st['yaw']), 'return') else 1)
if a.setpose:                                             # AMCL initial pose (no motion): x y yaw_deg from tools/aiw_lidar_match.py
    from geometry_msgs.msg import PoseWithCovarianceStamped
    rclpy.init(); n = N(); pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1); m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'; m.pose.pose = pose(a.setpose[0], a.setpose[1], math.radians(a.setpose[2])).pose
    m.pose.covariance[0] = m.pose.covariance[7] = 0.05; m.pose.covariance[35] = 0.02
    for _ in range(3): m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); n.spin(1)
    x, y, yaw = n.robot(); print('AMCL now (%.2f, %.2f, %.0f deg)' % (x, y, math.degrees(yaw)))
    sys.exit(0 if math.dist((x, y), a.setpose[:2]) < 0.15 else 1)
if a.align:                                               # camera-guided correction: the object seen at (fx, fy) in base_link
    # should be at (tx, ty). Turn so its bearing matches, then close the range along the line to it -- a turn and a
    # short straight drive, which the controller can do exactly (it cannot shift sideways). Uses the map pose only
    # for a 0.1-0.3 m relative move, so the map error at the desk does not matter.
    import subprocess
    fx, fy, tx, ty = a.align; r, b, rs, bs = math.hypot(fx, fy), math.atan2(fy, fx), math.hypot(tx, ty), math.atan2(ty, tx)
    d, dyaw = r - rs, b - bs
    print('ALIGN object now %.2f m at %.0f deg, wanted %.2f m at %.0f deg -> turn %.1f deg, drive %.2f m' % (r, math.degrees(b), rs, math.degrees(bs), math.degrees(dyaw), d))
    # 12/07: no limit on the turn (it was 30 deg: a can seen 45 cm to the side was left there and the run gave up);
    # the robot turns to what it sees and closes in.
    if abs(d) > 0.60: sys.exit('correction too large; not moving')
    if d < 0: print('object is closer than wanted: turning only (no reversing)'); d = 0.0
    rclpy.init(); n = N(); n.nav.wait_for_server(10); x, y, yaw = n.robot()
    goal = (x + d * math.cos(yaw + b), y + d * math.sin(yaw + b), yaw + dyaw)
    # no footprint test of my own here: at the desk the head camera marks the desk edge right in front of the base and
    # such a test refused a 7 cm correction that had worked all day (12/07, run 5). Nav2's controller checks the
    # footprint as it drives and aborts if it must; the caller then looks for another stand.
    print('robot (%.2f, %.2f, %.0f deg) -> (%.2f, %.2f, %.0f deg)' % (x, y, math.degrees(yaw), goal[0], goal[1], math.degrees(goal[2])))
    if not a.go: print('DRY RUN: not moving. add --go to drive.'); sys.exit(0)
    tol = lambda xy, yw: [subprocess.run(['ros2', 'param', 'set', '/controller_server', 'general_goal_checker.' + k, str(v)], capture_output=True) for k, v in (('xy_goal_tolerance', xy), ('yaw_goal_tolerance', yw))]
    tol(0.04, 0.04)
    try: ok = n.go(goal, 'align')
    finally: tol(0.25, 0.25)
    if ok: print('ARRIVED')
    sys.exit(0)
if a.pose:
    rclpy.init(); n = N(); n.plan.wait_for_server(10); n.nav.wait_for_server(10)
    start = n.robot(); goal = (a.pose[0], a.pose[1], math.radians(a.pose[2]))
    L = n.compute(start, goal); print('robot (%.2f, %.2f, %.0f deg) -> pose (%.2f, %.2f, %.0f deg), path %s' % (start[0], start[1], math.degrees(start[2]), a.pose[0], a.pose[1], a.pose[2], 'none' if L is None else '%.1f m' % L))
    if L is None: sys.exit('no path to the pose')
    # a path much longer than the straight line is the planner going round the desk the other way (12/04: 10.6 m through
    # unmapped floor; 12/07: the drive home went up the desk's east side and the base hit the desk). Not driven.
    if L > 1.6 * math.dist(start[:2], goal[:2]) + 1.5: sys.exit('no path to the pose: the only path is a %.1f m detour; not driving' % L)
    if not a.go: print('DRY RUN: not moving. add --go to drive.'); sys.exit(0)
    if not a.refine: json.dump({'x': start[0], 'y': start[1], 'yaw': start[2]}, open(START_FILE, 'w'))
    if n.go(goal, 'to pose'): print('ARRIVED')
    sys.exit(0)
if a.seen:
    rclpy.init(); n = N(); x, y, yaw = n.robot(); a.obj = (x + a.seen[0] * math.cos(yaw) - a.seen[1] * math.sin(yaw), y + a.seen[0] * math.sin(yaw) + a.seen[1] * math.cos(yaw))
if a.obj:
    ox, oy = a.obj; print('object (camera) at map (%.2f, %.2f)' % (ox, oy))
else:
    hits = find_object(a.name)
    if not hits: sys.exit('object not found: ' + a.name)
    if len(hits) > 1: print('multiple matches, using first:', [h['name'] for h in hits])
    o = hits[0]; ox, oy, oz = o['position']; print('object %s at map (%.2f, %.2f), z %.2f' % (o['name'], ox, oy, oz))
if not a.seen: rclpy.init(); n = N()
if a.expect:                                              # the scene-graph position seen from where the robot stands now
    x, y, yaw = n.robot(); dx, dy = ox - x, oy - y
    print('EXPECT %.3f %.3f' % (math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy)); sys.exit(0)
n.plan.wait_for_server(10); n.nav.wait_for_server(10); n.costmap()
start = n.robot(); print('robot start (%.2f, %.2f, yaw %.0f deg)' % (start[0], start[1], math.degrees(start[2])))
# candidate poses around the object: the base faces it with the object a.dist ahead and a.ty to the side. A pose whose
# base rectangle touches an obstacle cell is dropped (12/04: the nearest pose had the nose 7 cm from the desk corner and
# the controller refused it). For a grasp stand (--stand D) the base first stops D from the object, the camera-guided
# correction then closes in to a.dist (it cannot reverse), so both rectangles must be clear.
far = a.stand if a.stand else a.dist
at = lambda d, yaw: (ox - (d * math.cos(yaw) - a.ty * math.sin(yaw)), oy - (d * math.sin(yaw) + a.ty * math.cos(yaw)))
best = None; n_clear = 0
for k in range(36):
    yaw = k * math.pi / 18; gx, gy = at(far, yaw)
    if any(abs((math.degrees(yaw) - float(v) + 180) % 360 - 180) < 25 for v in a.avoid.split(',') if v): continue
    cost = max(n.foot_cost(gx, gy, yaw), n.foot_cost(*at(a.dist, yaw), yaw))
    if cost >= 100: continue
    n_clear += 1; L = n.compute(start, (gx, gy, yaw))
    if L is not None and (best is None or L < best[0]): best = (L, gx, gy, yaw)
print('%d of 36 directions have the base clear of obstacle cells' % n_clear)
if best is None: sys.exit('no reachable approach pose at dist %.2f' % far)
goal = best[1:]
if a.stand: print('STAND %.3f %.3f %.1f path %.1f' % (goal[0], goal[1], math.degrees(goal[2]), best[0]))
print('approach pose (%.2f, %.2f) facing %.0f deg, path %.1f m' % (goal[0], goal[1], math.degrees(goal[2]) % 360, best[0]))
if not a.go: print('DRY RUN: not moving. add --go to drive.'); sys.exit(0)
if not a.refine: json.dump({'x': start[0], 'y': start[1], 'yaw': start[2]}, open(START_FILE, 'w'))
if n.go(goal, 'to object'):
    print('ARRIVED')
    if a.phase == 'both': print('waiting %.0f s (manipulation goes here)' % a.wait); n.spin(a.wait); n.go(start, 'return')
