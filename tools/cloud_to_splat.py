# The MatterPak point cloud as a 3DGS .ply (the layout 3DGRUT's PLYImporter reads: x y z, f_dc_0..2, f_rest_0..44, opacity, scale_0..2,
# rot_0..3, pre-activation: opacity -> sigmoid, scale -> exp, f_dc = SH degree 0). Visuals for Isaac Sim the way NVIDIA's
# NuRec / World Labs / Niantic scenes do it: Gaussians for the look, an aligned mesh for collision
# (warehouse_itp_rebuilt.usd). No images ship in a MatterPak, so nothing is trained: one Gaussian per voxel of the
# measured cloud, a disc lying on the local surface (normal from PCA).
# World frame = the map USDs' frame (MatterPak + env_itp.usd's +7.1048 m in y).
#   python tools/cloud_to_splat.py [voxel_m]          -> work/warehouse_splat.ply
import sys

import numpy as np
import open3d as o3d

VOX = float(sys.argv[1]) if len(sys.argv) > 1 else 0.015
DY = 7.10481953601125
C0 = 0.28209479177387814                       # SH degree-0 basis constant
c = np.load("/home/sehoon/Documents/GitHub/real-manipulation/work/cloud.npy")
pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(c[:, :3].astype(np.float64)))
pc.colors = o3d.utility.Vector3dVector(c[:, 3:6].astype(np.float64) / 255.0)
del c
pc = pc.voxel_down_sample(VOX)
pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=3 * VOX, max_nn=20))
p, rgb, n = np.asarray(pc.points), np.asarray(pc.colors), np.asarray(pc.normals)
p = p + [0.0, DY, 0.0]
# Robots that were standing in the warehouse when it was scanned (point-cloud side/top views, work/candidates.png): three
# low yellow/black mobile robots, 22-28 cm tall. Out of the map; the floor they hid is filled with the surrounding floor.
ROBOTS = [((-3.85, -3.10), (3.85, 4.50)), ((-3.05, -2.30), (-2.45, -0.95)), ((-4.85, -4.35), (-6.65, -5.75))]
fill_p, fill_c = [], []
for (x0, x1), (y0, y1) in ROBOTS:
    inbox = (p[:, 0] > x0) & (p[:, 0] < x1) & (p[:, 1] > y0) & (p[:, 1] < y1)
    ring = (p[:, 0] > x0 - 0.3) & (p[:, 0] < x1 + 0.3) & (p[:, 1] > y0 - 0.3) & (p[:, 1] < y1 + 0.3) & ~inbox & (np.abs(p[:, 2]) < 0.02)
    keep = ~(inbox & (p[:, 2] > 0.015))
    floor_c = np.median(rgb[ring], 0)
    rgb = rgb.copy(); rgb[inbox] = floor_c                 # the robot's shadow on the floor goes with it
    p, rgb, n = p[keep], rgb[keep], n[keep]
    gx, gy = np.meshgrid(np.arange(x0, x1, VOX), np.arange(y0, y1, VOX))
    fill_p.append(np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], 1))
    fill_c.append(np.tile(floor_c, (gx.size, 1)))
p = np.concatenate([p] + fill_p); rgb = np.concatenate([rgb] + fill_c)
n = np.concatenate([n] + [np.tile([0.0, 0.0, 1.0], (len(f), 1)) for f in fill_p])
# NuRec stores positions as float16 (precision 16, as NVIDIA's own scenes): around the scene centre, not the world origin,
# so 13 m off-centre is ~8 mm instead of 1.6 cm at 20 m. The scene puts the volume back at CENTER.
CENTER = np.round((p.min(0) + p.max(0)) / 2, 3)
p = p - CENTER

# quaternion (w, x, y, z) turning the local z axis onto the normal
z = np.array([0.0, 0.0, 1.0])
axis = np.cross(np.broadcast_to(z, n.shape), n)
s = np.linalg.norm(axis, axis=1, keepdims=True)
cosang = n @ z
ang = np.arctan2(s[:, 0], cosang)
axis = np.where(s > 1e-8, axis / np.maximum(s, 1e-12), [1.0, 0.0, 0.0])
q = np.concatenate([np.cos(ang / 2)[:, None], axis * np.sin(ang / 2)[:, None]], 1)

N = len(p)
sig = 0.6 * VOX                                 # in-plane: neighbours overlap; along the normal: thin
fields = [("x", p[:, 0]), ("y", p[:, 1]), ("z", p[:, 2]),
          ("f_dc_0", (rgb[:, 0] - 0.5) / C0), ("f_dc_1", (rgb[:, 1] - 0.5) / C0), ("f_dc_2", (rgb[:, 2] - 0.5) / C0),
          *[(f"f_rest_{i}", np.zeros(N)) for i in range(45)],   # standard 3DGS layout: SH degree 3, higher bands 0
          ("opacity", np.full(N, np.log(0.95 / 0.05))),
          ("scale_0", np.full(N, np.log(sig))), ("scale_1", np.full(N, np.log(sig))), ("scale_2", np.full(N, np.log(0.15 * sig))),
          ("rot_0", q[:, 0]), ("rot_1", q[:, 1]), ("rot_2", q[:, 2]), ("rot_3", q[:, 3])]
arr = np.empty(N, dtype=[(k, "<f4") for k, _ in fields])
for k, v in fields:
    arr[k] = v
out = "/home/sehoon/Documents/GitHub/real-manipulation/work/warehouse_splat%s.ply" % ("" if VOX == 0.015 else "_%dmm" % round(VOX * 1000))
with open(out, "wb") as f:
    f.write(("ply\nformat binary_little_endian 1.0\nelement vertex %d\n" % N
             + "".join(f"property float {k}\n" for k, _ in fields) + "end_header\n").encode())
    f.write(arr.tobytes())
print(f"[splat] {N} Gaussians (voxel {VOX * 100:.1f} cm) -> {out}, centre {CENTER.tolist()} (put back in the scene), "
      f"local bbox {p.min(0).round(2)} .. {p.max(0).round(2)}")
assert np.allclose(np.linalg.norm(q, axis=1), 1, atol=1e-5)
