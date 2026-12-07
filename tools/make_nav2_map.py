# Nav2 occupancy map of the warehouse from the same point cloud extract_layout.py reads (work/cloud.npy, world frame of the
# map USDs: y += DY). A 2D laser sees one height, so the map is the slab of points where the AI Worker's lidars scan:
# lidar_{l,r}_link is 0.344 m above base_link (assets/robots/FFW/ffw_description/urdf/ffw_sg2_follower.urdf:30,46), base_link
# on the floor -> slab 0.2..0.5 m above the floor.
# Free = what the robot spot can reach without crossing an occupied cell, and inside the outermost walls of work/layout.json
# (the scan has points and gaps beyond them); everything else stays unknown.
#   python tools/make_nav2_map.py [out_dir=maps/nav2]   -> map.pgm + map.yaml (Nav2 map_server format)
#   STAGES=<dir> also writes the four steps as pictures (all points / lidar slab / occupied / free) for the video
import json
import os
import sys

import cv2
import numpy as np

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(R, "maps", "nav2")
DY, RES = 7.10481953601125, 0.05            # same shift and cell size as extract_layout.py
SLAB = (0.2, 0.5)                            # m above the floor
MIN_HITS = 3                                 # points per 5 cm cell, against scan noise
START = (-7.0, 3.5)                          # robot spot in scenes/warehouse_ffw_sg2.usda, open floor
ROBOT_RADIUS = 0.4                           # navigation.yaml robot_radius; Nav2 inflates, so the map stays raw

p = np.array(np.load(os.path.join(R, "work", "cloud.npy"), mmap_mode="r")[::2, :3])
p[:, 1] += DY
floor_z = float(np.median(p[np.abs(p[:, 2]) < 0.05, 2]))
x0, y0 = p[:, 0].min() - 0.5, p[:, 1].min() - 0.5
H, W = int((p[:, 1].max() + 0.5 - y0) / RES) + 1, int((p[:, 0].max() + 0.5 - x0) / RES) + 1
s = p[(p[:, 2] > floor_z + SLAB[0]) & (p[:, 2] < floor_z + SLAB[1])]
ij = ((s[:, :2] - (x0, y0)) / RES).astype(int)
hits = np.zeros((H, W), np.int32)
np.add.at(hits, (ij[:, 1], ij[:, 0]), 1)
occ = (hits >= MIN_HITS).astype(np.uint8)
occ = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))   # close pinholes in walls so the flood stays in

lay = json.load(open(os.path.join(R, "work", "layout.json")))
wx, wy = lay["walls_x"], lay["walls_y"]
inside = np.zeros((H, W), bool)               # the hall: between the outermost walls (their own cells stay occupied)
inside[int((min(wy) - y0) / RES):int((max(wy) - y0) / RES) + 1, int((min(wx) - x0) / RES):int((max(wx) - x0) / RES) + 1] = True

seed = (int((START[1] - y0) / RES), int((START[0] - x0) / RES))
assert occ[seed] == 0, "robot spot is inside an occupied cell"
fill = np.zeros((H + 2, W + 2), np.uint8)
free = (1 - (occ | ~inside)).astype(np.uint8)
cv2.floodFill(free, fill, (seed[1], seed[0]), 2, flags=4)
free = free == 2

img = np.full((H, W), 205, np.uint8)         # unknown
img[free] = 254
img[occ == 1] = 0
img = img[::-1]                              # pgm row 0 is the top (max y); map origin is the lower-left corner
os.makedirs(OUT, exist_ok=True)
cv2.imwrite(os.path.join(OUT, "map.pgm"), img)
open(os.path.join(OUT, "map.yaml"), "w").write(
    f"image: map.pgm\nmode: trinary\nresolution: {RES}\norigin: [{x0:.3f}, {y0:.3f}, 0.0]\n"
    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
n_free = int(free.sum())
print(f"[nav2_map] {W}x{H} cells, {n_free * RES * RES:.0f} m2 free, {int(occ.sum())} occupied, origin ({x0:.2f}, {y0:.2f})")
assert n_free * RES * RES > 20, "flood did not get out of a small pocket: walls closed too tight or the seed is boxed in"

if os.environ.get("STAGES"):                  # the steps above as north-up pictures of the hall, for tools/aiw_explain_video.py
    os.makedirs(os.environ["STAGES"], exist_ok=True)
    allc = np.zeros((H, W), np.float32)
    ia = ((p[:, :2] - (x0, y0)) / RES).astype(int)
    np.add.at(allc, (ia[:, 1], ia[:, 0]), 1)
    rows, cols = np.where(inside.any(1))[0], np.where(inside.any(0))[0]
    y_a, y_b, x_a, x_b = rows[0], rows[-1], cols[0], cols[-1]
    pics = {"1_all_points": cv2.applyColorMap((255 * np.log1p(allc) / np.log1p(allc.max())).astype(np.uint8), cv2.COLORMAP_VIRIDIS),
            "2_lidar_slab": cv2.cvtColor(((hits > 0) * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR),
            "3_occupied": cv2.cvtColor((255 * occ).astype(np.uint8), cv2.COLOR_GRAY2BGR),
            "4_free_space": cv2.cvtColor(img[::-1], cv2.COLOR_GRAY2BGR)}
    for k, v in pics.items():
        v = v[y_a:y_b + 1, x_a:x_b + 1][::-1]
        cv2.imwrite(os.path.join(os.environ["STAGES"], k + ".png"), cv2.resize(v, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
