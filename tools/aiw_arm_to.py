# Real AI Worker, one arm, slowly, through joint waypoints (runs on the robot: /workspace/aiw_arm_to.py).
#   python3 aiw_arm_to.py up      from the hanging home pose: out to the side first, fold the forearm up there, then
#                                 bring it in -- the hand ends 1.2 m high (the carry pose), above any desk, BEFORE the
#                                 base drives to one. 12/04: a plan that started with the arm hanging came up through
#                                 the desk edge the camera had not seen.
#   python3 aiw_arm_to.py home    the same way back
# SIDE=r|l, SPEED rad/s of the fastest joint (default 0.12). Gripper: kept where it is commanded (--grip, default 0).
import os, sys, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration
S = os.environ.get('SIDE', 'r'); SPEED = float(os.environ.get('SPEED', '0.12'))
J = [f'arm_{S}_joint{i}' for i in range(1, 8)] + [f'gripper_{S}_joint1']
CARRY = [0.3, 0, 0, -2.6, 0, 0, 0]; OUT = -0.45        # joint2 < 0: the arm away from the body
WAYS = {'up': [[0, OUT, 0, 0, 0, 0, 0], [0.3, OUT, 0, -2.6, 0, 0, 0], CARRY],
        'home': [[0.3, OUT, 0, -2.6, 0, 0, 0], [0, OUT, 0, 0, 0, 0, 0], [0] * 7]}[sys.argv[1]]
grip = float(sys.argv[sys.argv.index('--grip') + 1]) if '--grip' in sys.argv else 0.0
rclpy.init(); n = Node('arm_to'); cur = {}
n.create_subscription(JointState, '/joint_states', lambda m: cur.update(zip(m.name, m.position)), 10)
while not all(j in cur for j in J): rclpy.spin_once(n, timeout_sec=0.2)
q = [cur[j] for j in J[:7]]; print('from', [round(v, 2) for v in q])
if max(abs(a - b) for a, b in zip(q, WAYS[-1])) < 0.03: print('already there'); sys.exit(0)
start = [0] * 7 if sys.argv[1] == 'up' else CARRY
if max(abs(a - b) for a, b in zip(q, start)) > 0.15: sys.exit('arm is not at the %s pose this move starts from; not moving' % ('home' if sys.argv[1] == 'up' else 'carry'))
g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = J; t = 0.0
for w in WAYS:
    seg = max(abs(a - b) for a, b in zip(q, w)); k = max(1, int(seg / 0.2))
    for i in range(1, k + 1):
        t += seg / k / SPEED; p = [a + (b - a) * i / k for a, b in zip(q, w)]
        g.trajectory.points.append(JointTrajectoryPoint(positions=p + [grip], time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9))))
    q = w
print('%d points, %.0f s' % (len(g.trajectory.points), t))
c = ActionClient(n, FollowJointTrajectory, f'/arm_{S}_controller/follow_joint_trajectory'); c.wait_for_server()
f = c.send_goal_async(g); rclpy.spin_until_future_complete(n, f); h = f.result()
if not h.accepted: sys.exit('goal rejected')
r = h.get_result_async(); rclpy.spin_until_future_complete(n, r); e = r.result().result.error_code
for _ in range(10): rclpy.spin_once(n, timeout_sec=0.1)
print('error_code', e, 'now', [round(cur[j], 2) for j in J[:7]]); sys.exit(0 if e == 0 else 1)
