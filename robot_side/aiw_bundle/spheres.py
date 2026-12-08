# Which robot collision spheres touch the camera-seen scene at the captured joint state? CPU only, moves nothing.
#   python spheres.py <capture_dir>
import json, os, sys
import numpy as np
import yaml
from PIL import Image
from scipy.spatial import cKDTree

R = "/workspace/aiw/real-manipulation"
sys.path.insert(0, os.environ.get("GGX", "/workspace/aiw/GraspGenX"))
sys.path.insert(0, R + "/tools")
from graspgenx.utils.scene_loaders import depth_to_camera_xyz, transform_xyz  # noqa: E402
import aiw_prepare_capture as P  # noqa: E402

cap = sys.argv[1]
K = np.asarray(json.load(open(cap + "/camera_info.json"))["K"], float)
q = json.load(open(cap + "/joints.json"))
meta = json.load(open(cap + "/meta_data.json"))
depth = np.load(cap + "/depth.npy")
seg = np.array(Image.open(cap + "/seg.png"))
lm = meta["label_map"]
cam_pose = np.asarray(meta["camera_pose"])
valid = depth > 0
for name, lid in lm.items():          # drop the robot-labelled and target pixels, like e2e does
    valid &= seg != lid
xyz = transform_xyz(depth_to_camera_xyz(depth, K).reshape(-1, 3), cam_pose).reshape(depth.shape + (3,))[valid]
print(f"scene points (robot and target removed): {len(xyz)}; label_map {lm}")
tree = cKDTree(xyz[::2])

cfg = yaml.safe_load(open(R + "/assets/robots/FFW/curobo/ffw_sg2_right_arm.yml"))
k = cfg["robot_cfg"]["kinematics"] if "robot_cfg" in cfg else cfg["kinematics"]
buf = float(k.get("collision_sphere_buffer", 0.0) or 0.0)
robot = P.load_robot()
robot.update_cfg({j: float(q.get(j, 0.0)) for j in robot.actuated_joint_names})
print(f"collision_sphere_buffer {buf}")
rows = []
for link, spheres in (k["collision_spheres"] or {}).items():
    if link not in robot.link_map:
        continue
    T = robot.get_transform(link, "base_link")
    for s in spheres:
        c = (T @ np.append(np.asarray(s["center"], float), 1.0))[:3]
        r = float(s["radius"]) + buf
        d, i = tree.query(c)
        rows.append((d - r, link, np.round(c, 2).tolist(), r, np.round(tree.data[i], 2).tolist()))
rows.sort(key=lambda t: t[0])
print("clearance = distance to nearest scene point minus sphere radius (<=0 means touching):")
for cl, link, c, r, p in rows[:14]:
    print(f"  {cl:+.3f} m  {link:<24} sphere at {c} r={r:.3f}   nearest scene point {p}")
by = {}
for cl, link, *_ in rows:
    by.setdefault(link, []).append(cl)
print("per link: min clearance, spheres <= 0.01 m")
for link, v in sorted(by.items(), key=lambda t: min(t[1])):
    if min(v) <= 0.05:
        print(f"  {link:<24} min {min(v):+.3f}  touching {sum(1 for x in v if x <= 0.01)}/{len(v)}")
