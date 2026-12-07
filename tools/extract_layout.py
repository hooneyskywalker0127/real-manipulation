# Layout of the warehouse from the MatterPak point cloud, for building a clean map (not a reconstruction): every object
# standing on the floor as an oriented box (centre, size, yaw, height, mean colour), world frame of the map USDs.
# 5 cm occupancy of points 0.05..2.5 m high -> connected components -> minimum-area rectangle per component.
#   python tools/extract_layout.py           -> work/layout.json, work/layout.png
import json

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DY = 7.10481953601125
RES = 0.05
c = np.load("/home/sehoon/Documents/GitHub/real-manipulation/work/cloud.npy", mmap_mode="r")
p = np.array(c[::2])
p[:, 1] += DY
floor_z = float(np.median(p[np.abs(p[:, 2]) < 0.05, 2]))
obj = p[(p[:, 2] > floor_z + 0.05) & (p[:, 2] < 2.5)]
# walls: histogram peaks of the points 1.9-2.5 m high (only walls and pillars reach there); a 12 cm band each side goes,
# so what stands against a wall separates from it
WALLS_X, WALLS_Y, BAND = (-20.70, 2.80, 4.85), (-8.65, 9.45), 0.12
near = np.zeros(len(obj), bool)
for wx in WALLS_X:
    near |= np.abs(obj[:, 0] - wx) < BAND
for wy in WALLS_Y:
    near |= np.abs(obj[:, 1] - wy) < BAND
# pillars: 0.8 m square columns (x peaks -11.33/-10.53, -3.28/-2.48, ...), found as 1.9-2.5 m-high components ~0.8 m wide
hi = p[(p[:, 2] > 1.9) & (p[:, 2] < 2.5)]
hi = hi[~np.any([np.abs(hi[:, 0] - wx) < BAND for wx in WALLS_X] + [np.abs(hi[:, 1] - wy) < BAND for wy in WALLS_Y], 0)]
hij = ((hi[:, :2] - (p[:, :2].min(0) - 0.2)) / RES).astype(int)
hocc = np.zeros(hij.max(0)[::-1] + 1, np.uint8); hocc[hij[:, 1], hij[:, 0]] = 1
hocc = cv2.morphologyEx(hocc, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
hn, hlab = cv2.connectedComponents(hocc)
pillars = []
for k in range(1, hn):
    ys, xs = np.nonzero(hlab == k)
    (cx, cy), (w, h), ang = cv2.minAreaRect(np.stack([xs, ys], 1).astype(np.float32))
    if 0.55 < w * RES < 1.0 and 0.55 < h * RES < 1.0:
        o0 = p[:, :2].min(0) - 0.2
        pillars.append({"centre": [float(o0[0] + (cx + 0.5) * RES), float(o0[1] + (cy + 0.5) * RES)], "size": [float(w * RES), float(h * RES)], "yaw_deg": float(ang)})
for pl in pillars:
    near |= (np.abs(obj[:, 0] - pl["centre"][0]) < 0.5) & (np.abs(obj[:, 1] - pl["centre"][1]) < 0.5)
obj = obj[~near]
lo = obj[:, :2].min(0) - 0.2
ij = ((obj[:, :2] - lo) / RES).astype(int)
H, W = ij[:, 1].max() + 1, ij[:, 0].max() + 1
cnt = np.zeros((H, W), np.int32)
np.add.at(cnt, (ij[:, 1], ij[:, 0]), 1)
occ = (cnt >= 3).astype(np.uint8)
occ = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
n, lab = cv2.connectedComponents(occ, connectivity=8)
cell = lab[ij[:, 1].clip(0, H - 1), ij[:, 0].clip(0, W - 1)]
boxes = []
for k in range(1, n):
    ys, xs = np.nonzero(lab == k)
    if len(xs) < 6:                                   # < 150 cm^2: noise
        continue
    pts = np.stack([xs, ys], 1).astype(np.float32)
    (cx, cy), (w, h), ang = cv2.minAreaRect(pts)
    sel = obj[cell == k]
    if len(sel) < 50:
        continue
    boxes.append({"id": len(boxes), "centre": [float(lo[0] + (cx + 0.5) * RES), float(lo[1] + (cy + 0.5) * RES)],
                  "size": [float(w * RES), float(h * RES)], "yaw_deg": float(ang),
                  "z_top": float(np.percentile(sel[:, 2], 98) - floor_z), "n_points": int(len(sel)),
                  "colour": [int(v) for v in np.median(sel[:, 3:6], 0)]})
json.dump({"floor_z": floor_z, "res": RES, "walls_x": WALLS_X, "walls_y": WALLS_Y, "pillars": pillars, "boxes": boxes}, open("/home/sehoon/Documents/GitHub/real-manipulation/work/layout.json", "w"), indent=1)

fig, ax = plt.subplots(figsize=(20, 17))
s = obj[::8]
ax.scatter(s[:, 0], s[:, 1], s=0.2, c=s[:, 3:6] / 255)
for b in boxes:
    r = cv2.boxPoints(((b["centre"][0], b["centre"][1]), tuple(b["size"]), b["yaw_deg"]))
    ax.add_patch(plt.Polygon(r, fill=False, ec="r", lw=1))
    ax.text(b["centre"][0], b["centre"][1], f'{b["id"]}\n{b["z_top"]:.1f}', fontsize=7, color="b", ha="center")
for pl in pillars:
    ax.add_patch(plt.Polygon(cv2.boxPoints((tuple(pl["centre"]), tuple(pl["size"]), pl["yaw_deg"])), fill=True, fc="g", alpha=.5))
for wx in WALLS_X: ax.axvline(wx, color="m", lw=1)
for wy in WALLS_Y: ax.axhline(wy, color="m", lw=1)
ax.set_aspect("equal"); ax.set_xticks(np.arange(-21, 6)); ax.set_yticks(np.arange(-11, 12)); ax.grid(alpha=.3)
plt.tight_layout(); plt.savefig("/home/sehoon/Documents/GitHub/real-manipulation/work/layout.png", dpi=55)
print(f"[layout] floor z {floor_z:.3f}, {len(pillars)} pillars, {len(boxes)} objects -> work/layout.json, work/layout.png")
