# Real AI Worker: the arm that holds an object carries it over the box the camera sees, lets go, and folds back.
# cuRobo plans the move with the held object attached to the hand (AttachmentManager, as the carry in
# GraspGenX end2end/tasks.py PickAndCarryTask) around the box's four walls, the table it stands on and the map boxes.
#   graspgenx env, GPU, cwd anywhere:
#   SIDE=r python tools/aiw_put_in_box.py RUN --pick-run PICK_RUN [--y-off -0.10]
# RUN/capture: a prepared head-camera frame in which find_by_text labelled the box obj_bin, and joints.json (the arm
# is planned from the joints measured there). PICK_RUN: the run that picked the object (its grasp pose and how far the
# object hangs below the fingertips). Writes RUN/trajectory.json (rows: 7 arm joints + gripper), RUN/env.yaml (the
# boxes, for tools/aiw_check_traj.py) and prints [put] lines. Nothing is sent from here.
# The hand may be turned any way that keeps the object below or beside the fingers (tried: as grasped, then the
# forearm-level hand of tools/aiw_present.py); a candidate that takes an arm joint to its limit is skipped.
# FACE_ONLY=1: only print "BOXFACE x y" (the box's near wall and its middle across, base_link) and exit -- what
# tools/put_in_box.sh aligns the base on. SHIFT_X=d: offline what-if, as if the robot stood d m closer to the box.
# HANDS_ONLY=grasped: offline comparison, only the hand as it grasped (turned about the vertical) is tried
# (tools/put_in_box_sweep.sh runs both over a range of SHIFT_X).
import argparse, json, logging, os, re, subprocess, sys
import numpy as np, yaml

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GGX = os.environ.get("GGX", "/home/sehoon/Projects/GraspGenX")
sys.path.insert(0, GGX); sys.path.insert(0, os.path.join(GGX, "end2end"))
ap = argparse.ArgumentParser()
ap.add_argument("run"); ap.add_argument("--pick-run", required=True)
ap.add_argument("--y-off", type=float, default=None, help="where over the box, m from its centre along y (default: 0.10 to the arm's own side)")
ap.add_argument("--clear", type=float, default=0.05, help="m between the object's bottom and the box rim on the way over")
a = ap.parse_args()
SIDE = os.environ.get("SIDE", "r"); ARMN = "left" if SIDE == "l" else "right"
RUN, CAP = a.run, os.path.join(a.run, "capture")
WALL_PAD, T_WALL, RAD, MARGIN = float(os.environ.get("WALL_PAD", "0.03")), 0.02, 0.04, 0.03
MOVE_FRAMES, HOLD, OPEN_FRAMES, FPS = 360, 30, 30, 30
logging.basicConfig(level=logging.WARNING)
say = lambda s: print(f"[put] {s}", flush=True)

from graspgenx.utils.scene_loaders import load_realworld_scene, depth_to_camera_xyz, transform_xyz
from PIL import Image

# ---- the box and its table, as the camera saw them (base_link)
objs = load_realworld_scene(CAP)["objects"]
if "obj_bin" not in objs:
    say("STOP: no box (obj_bin) in the capture"); sys.exit(2)
SHIFT = np.array([float(os.environ.get("SHIFT_X", "0")), 0.0, 0.0])      # offline what-if: the robot this much closer
b = np.asarray(objs["obj_bin"]["pc"]) - SHIFT; blo, bhi = np.percentile(b, 1, 0), np.percentile(b, 99, 0)
ztab, rim = float(blo[2]), float(bhi[2])
cx, cy = (blo[0] + bhi[0]) / 2, (blo[1] + bhi[1]) / 2; sx, sy = bhi[0] - blo[0], bhi[1] - blo[1]
print(f"BOXFACE {blo[0]:.3f} {cy:.3f}", flush=True)
if os.environ.get("FACE_ONLY"):
    sys.exit(0)
say(f"box seen: x {blo[0]:.2f}..{bhi[0]:.2f}, y {blo[1]:.2f}..{bhi[1]:.2f}, stands at z {ztab:.2f}, rim {rim:.2f} (base_link)")
meta = json.load(open(f"{CAP}/meta_data.json")); seg = np.array(Image.open(f"{CAP}/seg.png"))
xyz = transform_xyz(depth_to_camera_xyz(np.load(f"{CAP}/depth.npy"), np.asarray(json.load(open(f"{CAP}/camera_info.json"))["K"], float)).reshape(-1, 3),
                    np.asarray(meta["camera_pose"])).reshape(seg.shape + (3,)) - SHIFT
top = xyz[(np.abs(xyz[..., 2] - ztab) < 0.03) & (xyz[..., 0] > 0.15) & (xyz[..., 0] < 1.6) & (np.abs(xyz[..., 1]) < 1.0)]
boxes = []
tx0, tx1, ty0, ty1 = blo[0] - 0.05, bhi[0] + 0.05, blo[1] - 0.05, bhi[1] + 0.05      # at least the box's own footprint
if len(top) > 500:
    px0, px1 = np.percentile(top[:, 0], [2, 98]); py0, py1 = np.percentile(top[:, 1], [2, 98])
    tx0, tx1, ty0, ty1 = min(tx0, px0), max(tx1, px1), min(ty0, py0), max(ty1, py1)
boxes.append({"type": "cuboid", "name": "table", "dims": [float(tx1 - tx0), float(ty1 - ty0), float(ztab)],
              "pose": [float((tx0 + tx1) / 2), float((ty0 + ty1) / 2), float(ztab / 2), 1.0, 0.0, 0.0, 0.0]})   # solid to the floor
z0, z1, th = ztab, rim + WALL_PAD, T_WALL + WALL_PAD
for nm, c, d in [("bin_wall_far", (bhi[0] + (WALL_PAD - T_WALL) / 2, cy), (th, sy + 2 * WALL_PAD)),
                 ("bin_wall_near", (blo[0] - (WALL_PAD - T_WALL) / 2, cy), (th, sy + 2 * WALL_PAD)),
                 ("bin_wall_left", (cx, bhi[1] + (WALL_PAD - T_WALL) / 2), (sx, th)),
                 ("bin_wall_right", (cx, blo[1] - (WALL_PAD - T_WALL) / 2), (sx, th))]:
    boxes.append({"type": "cuboid", "name": nm, "dims": [float(d[0]), float(d[1]), float(z1 - z0)],
                  "pose": [float(c[0]), float(c[1]), float((z0 + z1) / 2), 1.0, 0.0, 0.0, 0.0]})
if os.environ.get("MAP_POSE"):
    mb = json.loads(subprocess.run([sys.executable, f"{R}/tools/aiw_map_boxes.py", *os.environ["MAP_POSE"].split(), str(ztab)],
                                   capture_output=True, text=True, check=True).stdout.splitlines()[-1])
    boxes += mb
else:                                                   # no map pose: still never behind the base (tools/aiw_map_boxes.py map_behind)
    boxes.append({"type": "cuboid", "name": "map_behind", "dims": [1.5, 3.0, 1.8], "pose": [-1.2, 0.0, 0.9, 1.0, 0.0, 0.0, 0.0]})
say(f"table top points: nearest x {np.percentile(top[:, 0], 0.5):.2f}" if len(top) else "table top not seen")
say(f"table x {tx0:.2f}..{tx1:.2f}, y {ty0:.2f}..{ty1:.2f}; {len(boxes)} obstacle boxes")
yaml.safe_dump({"name": "aiw_put_in_box", "assets": [], "extra_collision": boxes}, open(f"{RUN}/env.yaml", "w"), sort_keys=False)
open(f"{RUN}/e2e.log", "a").close()

# ---- the planner for this arm, the body as it stands in the capture (tools/build_aiw_curobo.py --carve-only was run on it)
import torch
from curobo.types import JointState
from e2e_grasp_demo import init_planner, load_yaml
from robot_profiles import RobotProfile
from tasks import PickAndDropInBinTask

cfg_path = os.path.join(GGX, "end2end", "robots", f"ffw_sg2_{ARMN}_arm.yaml")
robot_cfg = load_yaml(cfg_path); profile = RobotProfile.from_yaml(robot_cfg)
planner = init_planner(cfg_path, robot_cfg, {"cuboid": {x["name"]: {"dims": x["dims"], "pose": x["pose"]} for x in boxes}})
n_arm, n_plan = profile.n_arm, len(planner.joint_names)
js = lambda q: JointState.from_position(torch.tensor([(list(q) + [0.0] * n_plan)[:n_plan]], device="cuda", dtype=torch.float32),
                                        joint_names=planner.joint_names)


def fk(q):
    t = planner.compute_kinematics(js(q)).tool_poses.get_link_pose(profile.tool_frame)
    p = t.position.reshape(-1, 3)[0].detach().cpu().numpy().astype(float)
    w, x, y, z = t.quaternion.reshape(-1, 4)[0].detach().cpu().numpy().astype(float)
    return p, np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# ---- what the hand holds: the pick run's grasp (hand orientation with the object upright) and how far it hangs
plog = open(f"{a.pick_run}/e2e.log", errors="ignore").read()
m = re.search(r"below the fingertips \(([\d.]+) m at the grasp, table top ([\d.]+) m\)", plog)
segs = re.search(r"Segments: (.*)", plog)
if not m or not segs:
    say(f"STOP: {a.pick_run} has no grasp record"); sys.exit(2)
hang = float(m.group(1)) - float(m.group(2))
segs = [(n, int(k)) for n, k in re.findall(r"(\w+)=(\d+)", segs.group(1))]
i_g = int(np.cumsum([k for _, k in segs])[[n for n, _ in segs].index("hold_at_grasp")]) - 1
q_grasp = json.load(open(f"{a.pick_run}/trajectory.json"))["frames"][i_g]["joint_position"][:n_arm]
_, Rg = fk(q_grasp)                                   # the hand's orientation when the object stood upright in it
slots = planner.kinematics.config.kinematics_config.get_sphere_index_from_link_name("attached_object").shape[0]
down = np.linspace(0.0, max(hang + MARGIN - RAD, 0.0), slots)                 # sphere centres below the fingertips
local = np.array([0.0, 0.0, 0.12]) + np.stack([np.zeros(slots), np.zeros(slots), -down], 1) @ Rg   # tool frame: R^T (0,0,-d)
J = json.load(open(f"{CAP}/joints.json"))
q0 = [float(J[f"arm_{SIDE}_joint{k}"]) for k in range(1, 8)]
am = planner.attachment_manager
am.update(torch.tensor(np.concatenate([local, np.full((slots, 1), RAD)], 1), device="cuda", dtype=torch.float32), js(q0), link_name="attached_object")
say(f"held object: hangs {hang:.3f} m below the fingertips (from {os.path.basename(a.pick_run)}), {slots} spheres of {RAD} m attached; "
    f"lift {J['lift_joint']:.2f} m, arm starts at {np.round(q0, 2).tolist()}")

# ---- the goal. The object only has to end up over the opening with everything it has CLEAR above the rim; how the hand
# is turned is free. Tried in this order: the hand as it grasped (object upright), turned about the vertical; then the
# forearm-level hand of the hold-out pose (tools/aiw_present.py) rolled in quarter turns -- a can taken from above is
# then in front of the fingers and the arm reaches further. Hands that would carry the object ABOVE the fingers are
# left out. Over the box: this arm's side (y), and from just behind the near wall to the middle (x).
yoff = a.y_off if a.y_off is not None else (0.10 if SIDE == "l" else -0.10)
rz = lambda d: np.array([[np.cos(np.radians(d)), -np.sin(np.radians(d)), 0], [np.sin(np.radians(d)), np.cos(np.radians(d)), 0], [0, 0, 1]])
_, Rp = fk([0, 0, 0, -1.57, 0, 0, 0])
hands = [(f"as grasped, turned {d} deg", rz(d) @ Rg) for d in (0, 45, -45)] + [(f"forearm level, rolled {d} deg", Rp @ rz(d)) for d in (0, 90, -90, 180)]
if os.environ.get("HANDS_ONLY") == "grasped":
    hands = hands[:3]
col = local - [0.0, 0.0, 0.12]                                   # the held column from the fingertips, tool frame
LIM = planner.kinematics.get_joint_limits().position.detach().cpu().numpy().reshape(2, -1)
task, traj, used = PickAndDropInBinTask(), None, None
for bx in (blo[0] + 0.12, blo[0] + 0.16, cx):
    for name, Rw in hands:
        w = local @ Rw.T                                         # the column relative to the tool origin, base_link axes
        if (col @ Rw.T)[:, 2].mean() > 0.02:
            continue                                             # the object would sit on top of the fingers
        T = np.eye(4); T[:3, :3] = Rw
        T[:3, 3] = [bx - w[:, 0].mean(), cy + yoff - w[:, 1].mean(), rim + a.clear + RAD - w[:, 2].min()]
        traj = task._plan_to_world_pose(planner, profile, np.array(q0, np.float32), T, np.eye(4), target_frames=MOVE_FRAMES)
        if traj is not None and len(traj):
            # the rule of tools/aiw_check_traj.py, applied here so that the next hand is tried instead of the run ending:
            # no arm joint within 0.05 rad of a limit (a limit the arm starts on is not counted)
            F = np.asarray(traj)[:, :n_arm]
            near = [k for k in range(n_arm) if (F[:, k].min() < LIM[0][k] + 0.05 and F[0, k] > LIM[0][k] + 0.05) or (F[:, k].max() > LIM[1][k] - 0.05 and F[0, k] < LIM[1][k] - 0.05)]
            if near:
                say(f"  hand {name}, {bx - blo[0]:.2f} m behind the near wall: joint {[k + 1 for k in near]} would go to its limit; next"); traj = None; continue
            used = (name, bx, T[:3, 3].round(3).tolist()); break
    if used:
        break
am.detach("attached_object")
if not used:
    say("NO PLAN: cuRobo found no collision-free way over the box from here"); sys.exit(3)
say(f"planned: hand {used[0]}; object {used[1] - blo[0]:.2f} m behind the near wall, its lowest point {a.clear:.2f} m over the rim "
    f"({rim + a.clear - ztab:.2f} m over the box floor), tool at {used[2]}")

# ---- an independent look at the plan: the held column against the rim on the way (cuRobo's own FK, every 4th row)
low = 9.0
for q in traj[::4]:
    p, Rm = fk(q)
    pts = local @ Rm.T + p
    for w in pts:
        inside = blo[0] + 0.03 < w[0] < bhi[0] - 0.03 and blo[1] + 0.03 < w[1] < bhi[1] - 0.03
        near = blo[0] - 0.08 < w[0] < bhi[0] + 0.08 and blo[1] - 0.08 < w[1] < bhi[1] + 0.08
        if near and not inside:
            low = min(low, w[2] - RAD - rim)
p, Rm = fk(traj[-1]); end = (local @ Rm.T + p)
say(f"check: over the box walls the held object's lowest point is {low:.2f} m above the rim" if low < 9 else "check: the held object never passes over a wall")
say(f"check: at the release it is over ({end[:, 0].mean():.2f}, {end[:, 1].mean():.2f}); the box opening is x {blo[0]:.2f}..{bhi[0]:.2f}, y {blo[1]:.2f}..{bhi[1]:.2f}")
if low < 0.0 or not (blo[0] + 0.05 < end[:, 0].mean() < bhi[0] - 0.05 and blo[1] + 0.05 < end[:, 1].mean() < bhi[1] - 0.05):
    say("REFUSED: the held object would touch the rim or is not over the opening"); sys.exit(5)

# ---- rows: over the box (closed), hold, open, hold, back the same way (open)
CLOSED, OPENED = 1.1, 0.0
row = lambda q, g: list(map(float, q[:n_arm])) + [g]
rows = [row(q, CLOSED) for q in traj] + [row(traj[-1], CLOSED)] * HOLD
rows += [row(traj[-1], CLOSED + (OPENED - CLOSED) * (k + 1) / OPEN_FRAMES) for k in range(OPEN_FRAMES)] + [row(traj[-1], OPENED)] * (2 * HOLD)
n_open_end = len(rows)
rows += [row(q, OPENED) for q in traj[::-1]]
json.dump({"fps": FPS, "frames": [{"joint_position": r} for r in rows],
           "segments": [["move_over_box", len(traj)], ["hold", HOLD], ["open", OPEN_FRAMES], ["hold_open", 2 * HOLD], ["fold_back", len(traj)]]},
          open(f"{RUN}/trajectory.json", "w"))
say(f"trajectory: {len(rows)} rows at {FPS} fps ({len(rows) / FPS:.0f} s at full speed): over the box {len(traj)}, open at row {len(traj) + HOLD}, fold back from row {n_open_end}")
