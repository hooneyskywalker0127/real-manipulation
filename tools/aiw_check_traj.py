# Before a plan goes to the real arm: does any part of the arm pass through an obstacle box? (graspgenx env: yourdfpy)
#   python tools/aiw_check_traj.py RUN_DIR      exit 0 = clear, 5 = it does (nothing must be sent)
# An independent look at what cuRobo planned, on the planned joints themselves: points along the arm (elbow, forearm,
# wrist, gripper, fingertips) against every cuboid in RUN_DIR/env.yaml -- the table slab the camera saw and, with
# MAP_POSE, the map's desk (floor to table top), rack, walls and the no-go behind the base (tools/aiw_map_boxes.py).
# The fingertips may come within 1 cm of the table top (they close around an object standing on it); everything else
# keeps MARGIN. 12/04: a plan from the hanging pose came up through the desk edge; this check refuses that plan.
import json, os, sys, numpy as np, yaml, yourdfpy
RUN = sys.argv[1]; S = os.environ.get('SIDE', 'r'); R = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); MARGIN = 0.03
env = yaml.safe_load(open(f'{RUN}/env.yaml'))
boxes = []
for b in env.get('extra_collision', []):
    if b.get('type') != 'cuboid': continue
    x, y, z, qw, qx, qy, qz = b['pose']; yaw = 2 * np.arctan2(qz, qw)          # the boxes are only ever turned about z
    boxes.append((b['name'], np.array([x, y, z]), np.array(b['dims']) / 2, np.cos(yaw), np.sin(yaw)))
F = np.array([f['joint_position'][:7] for f in json.load(open(f'{RUN}/trajectory.json'))['frames']])
u = yourdfpy.URDF.load(f'{R}/assets/robots/FFW/ffw_description/urdf/ffw_sg2_follower.urdf', load_meshes=False, build_collision_scene_graph=False)
base = {j: 0.0 for j in u.actuated_joint_names}; base.update({k: v for k, v in json.load(open(f'{RUN}/capture/joints.json')).items() if k in base})
# 12/07: after the lift the hand holds something that hangs below the fingertips (it stood on the table when the fingers
# closed): the column from the fingertips straight down to the table top at the grasp, carried rigidly with the hand.
# From the end of the lift on, over the table or the desk, no point of that column may come within CLEAR of the top --
# a fold that swung down to 3 cm above the desk top knocked a can out of the hand.
import re
CLEAR = 0.02
seg = re.search(r'Segments: (.*)', open(f'{RUN}/e2e.log', errors='ignore').read())
seg = [(n, int(k)) for n, k in re.findall(r'(\w+)=(\d+)', seg.group(1))] if seg else []
names = [n for n, _ in seg]; ends = np.cumsum([k for _, k in seg])
i_grasp = int(ends[names.index('hold_at_grasp')]) - 1 if 'hold_at_grasp' in names else None
i_lifted = int(ends[names.index('lift_object')]) if 'lift_object' in names else None
tops = [b for b in boxes if b[0] == 'table' or b[0].startswith('map_desk')]
# 12/07 (2): the left arm reached a bottle from its right with the shoulder at its limit and knocked it over on the way.
# (a) no arm joint closer than LIM to a URDF limit anywhere on the plan; (b) on the way to the pre-grasp pose (before the
# straight-in move) no point of the wrist or the hand within OBJ of any point the camera saw of the object: cuRobo
# leaves the target out of its world on purpose, so nothing else looks at this.
LIM, OBJ = 0.05, 0.04
lims = [(u.joint_map[f'arm_{S}_joint{k}'].limit.lower, u.joint_map[f'arm_{S}_joint{k}'].limit.upper) for k in range(1, 8)]
# (the hanging start pose itself sits on a limit: joint 2 at 0. A limit the plan STARTS at is not counted)
near = [(k + 1, float(F[:, k].min()), float(F[:, k].max())) for k, (lo, hi) in enumerate(lims)
        if (F[:, k].min() < lo + LIM and F[0, k] > lo + LIM) or (F[:, k].max() > hi - LIM and F[0, k] < hi - LIM)]
i_pre = int(ends[names.index('go_to_pre_grasp_pose')]) if 'go_to_pre_grasp_pose' in names else None
ov = np.array([[float(v) for v in l.split()[1:4]] for l in open(f'{RUN}/object_seen.obj') if l.startswith('v ')]) if os.path.exists(f'{RUN}/object_seen.obj') else None
olo = ov if ov is not None and len(ov) else None; near_obj = 9.0
col = None; low_held = 9.0                              # the held column in the tool frame, set at the grasp row
bad = {}; lowest = 9.0
for i in range(0, len(F), 2):
    c = dict(base); c.update({f'arm_{S}_joint{k + 1}': float(v) for k, v in enumerate(F[i])}); u.update_cfg(c)
    L = {l: u.get_transform(f'arm_{S}_link{l}', 'base_link')[:3, 3] for l in (4, 5, 6, 7)}
    T = u.get_transform(f'gripper_{S}_rh_p12_rn_base', 'base_link'); tip = T[:3, 3] + T[:3, 2] * 0.12
    pts = [('elbow', L[4]), ('forearm', (L[4] + L[5]) / 2), ('forearm', L[5]), ('forearm', (L[5] + L[6]) / 2), ('wrist', L[6]), ('wrist', L[7]),
           ('gripper', T[:3, 3]), ('gripper', (T[:3, 3] + tip) / 2), ('fingertip', tip)]
    lowest = min(lowest, min(p[2] for _, p in pts))
    if i_pre is not None and olo is not None and i < i_pre:
        for part, p in pts[4:]:
            dd = float(np.sqrt(((olo - p) ** 2).sum(1).min())); near_obj = min(near_obj, dd)
            if dd < OBJ: bad.setdefault((part, 'the object itself, on the way to the pre-grasp'), (i, p.round(2).tolist()))
    if i_grasp is not None and col is None and i >= i_grasp and tops:
        top = max(b[1][2] + b[2][2] for b in tops if b[0] == 'table') if any(b[0] == 'table' for b in tops) else max(b[1][2] + b[2][2] for b in tops)
        w = np.stack([np.full(9, tip[0]), np.full(9, tip[1]), np.linspace(top, max(tip[2], top), 9)], 1)
        col = (w - T[:3, 3]) @ T[:3, :3]
    if i_lifted is not None and col is not None and i >= i_lifted:
        for q in col @ T[:3, :3].T + T[:3, 3]:
            for name, ctr, half, cy, sy in tops:
                d = q - ctr
                if abs(d[0] * cy + d[1] * sy) < half[0] + 0.05 and abs(-d[0] * sy + d[1] * cy) < half[1] + 0.05:
                    low_held = min(low_held, q[2] - (ctr[2] + half[2]))
                    if q[2] < ctr[2] + half[2] + CLEAR: bad.setdefault(('held object', name), (i, q.round(2).tolist()))
    for part, p in pts:
        for name, ctr, half, cy, sy in boxes:
            d = p - ctr; loc = np.array([d[0] * cy + d[1] * sy, -d[0] * sy + d[1] * cy, d[2]])
            m = (-0.01 if name == 'table' else 0.0 if name == 'map_desk' else MARGIN) if part == 'fingertip' else MARGIN
            if np.all(np.abs(loc) < half + m): bad.setdefault((part, name), (i, p.round(2).tolist()))
if near_obj < 9: print(f'[check] on the way to the pre-grasp the wrist and hand stay at least {near_obj:.2f} m from the object (needed {OBJ:.2f})')
if i_lifted is None or col is None: print('[check] no lift segment found in e2e.log: the held-object check did not run')
elif low_held < 9: print(f'[check] after the lift, over the table/desk, what the hand holds stays at least {low_held:.2f} m above the top (needed {CLEAR:.2f})')
print(f'[check] {len(boxes)} obstacle boxes ({", ".join(sorted({b[0].rstrip("0123456789").rstrip("_") for b in boxes}))}); lowest point of the arm on the way {lowest:.2f} m')
if near:
    print('[check] JOINT NEAR ITS LIMIT: ' + '; '.join(f'arm_{S}_joint{k} goes {lo:.2f}..{hi:.2f} (limits {lims[k - 1][0]:.2f}..{lims[k - 1][1]:.2f})' for k, lo, hi in near) + ' -- NOT sending'); sys.exit(5)
if bad:
    print('[check] THROUGH AN OBSTACLE: ' + '; '.join(f'{k[0]} in {k[1]} at frame {v[0]} {v[1]}' for k, v in list(bad.items())[:6]) + ' -- NOT sending'); sys.exit(5)
print('[check] clear of every box')
