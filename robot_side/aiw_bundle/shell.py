import json, os, sys, numpy as np, yaml
from PIL import Image
sys.path.insert(0, "/workspace/aiw/GraspGenX")
from graspgenx.utils.scene_loaders import depth_to_camera_xyz, transform_xyz
cap = "/workspace/aiw/real-manipulation/work/aiw/real3"
c = np.asarray(yaml.safe_load(open(cap + "/env.yaml"))["object_slot"]["world_position"], float)
K = np.asarray(json.load(open(cap + "/capture/camera_info.json"))["K"], float)
meta = json.load(open(cap + "/capture/meta_data.json")); depth = np.load(cap + "/capture/depth.npy"); seg = np.array(Image.open(cap + "/capture/seg.png"))
valid = depth > 0
for lid in meta["label_map"].values(): valid &= seg != lid
xyz = transform_xyz(depth_to_camera_xyz(depth, K).reshape(-1, 3), np.asarray(meta["camera_pose"])).reshape(depth.shape + (3,))[valid]
d = np.linalg.norm(xyz - c, axis=1)
print("object centre (base_link):", np.round(c, 3).tolist())
for lo, hi in ((0, 0.25), (0.25, 0.4), (0.4, 0.6), (0.6, 0.8), (0.8, 1.0), (1.0, 99)):
    m = (d >= lo) & (d < hi); p = xyz[m]
    print(f"{lo:.2f}-{hi:.2f} m from can: {int(m.sum()):6d} pts", "" if not m.any() else f"x {p[:,0].min():+.2f}..{p[:,0].max():+.2f}  y {p[:,1].min():+.2f}..{p[:,1].max():+.2f}  z {p[:,2].min():+.2f}..{p[:,2].max():+.2f}")
m = (d >= 0.4) & (d < 0.6); p = xyz[m]
g = np.floor(p / 0.15).astype(int); keys, cnt = np.unique(g, axis=0, return_counts=True)
print("densest 15cm cells in the 0.4-0.6 m shell (cell centre, count):")
for i in np.argsort(-cnt)[:8]:
    print("  ", np.round((keys[i] + 0.5) * 0.15, 2).tolist(), int(cnt[i]))
