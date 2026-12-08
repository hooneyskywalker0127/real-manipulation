import sys, json, numpy as np
from PIL import Image
d = sys.argv[1]
meta = json.load(open(d + "/meta_data.json")); K = np.array(meta["intrinsics"]); T = np.array(meta["camera_pose"])
dep = np.load(d + "/depth.npy"); v, u = np.nonzero((dep > 0) & np.isfinite(dep)); z = dep[v, u]
p = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z, np.ones_like(z)])
P = (T @ p)[:3].T
j = json.load(open(d + "/joints.json"))
print("joints head", j.get("head_joint1"), j.get("head_joint2"), "lift", j.get("lift_joint"))
print("camera pos", np.round(T[:3, 3], 3), "camera forward axis in base", np.round(T[:3, 2], 3))
c = P[(P[:, 0] > 0.3) & (P[:, 0] < 4) & (np.abs(P[:, 1]) < 2) & (P[:, 2] < -0.2) & (P[:, 2] > -1.2)]
idx = np.arange(len(c)); best = None
rng = np.random.default_rng(0)
for _ in range(300):
    s = c[rng.choice(len(c), 3, replace=False)]; n = np.cross(s[1] - s[0], s[2] - s[0])
    if np.linalg.norm(n) < 1e-9: continue
    n /= np.linalg.norm(n); n = n if n[2] > 0 else -n
    dist = np.abs((c - s[0]) @ n); inl = (dist < 0.02).sum()
    if best is None or inl > best[0]: best = (inl, n, s[0])
inl, n, p0 = best; m = np.abs((c - p0) @ n) < 0.02
A = c[m]; ctr = A.mean(0); n = np.linalg.svd(A - ctr)[2][-1]; n = n if n[2] > 0 else -n
pitch = np.degrees(np.arctan2(n[0], n[2])); roll = np.degrees(np.arctan2(n[1], n[2]))
print("floor points", m.sum(), "of", len(c))
print("floor normal", np.round(n, 4), "-> pitch %.2f deg (about y), roll %.2f deg" % (pitch, roll))
for x in (0.5, 1.0, 2.0, 3.0): print("floor z at x=%.1f: %.3f" % (x, ctr[2] - (n[0] * (x - ctr[0]) + n[1] * (0 - ctr[1])) / n[2]))
