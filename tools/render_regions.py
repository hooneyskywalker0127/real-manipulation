# Look at each region of the scan (MatterPak textured OBJ, offscreen) from above at an angle, with a 1 m grid in world
# coordinates, to list what stands there before placing assets. World frame = map USDs (OBJ y + 7.1048).
#   python tools/render_regions.py      -> work/regions/<name>.png
import os

import numpy as np
import open3d as o3d
from open3d.visualization import rendering

D = "/home/sehoon/Documents/GitHub/real-manipulation/Issac_미융파_isaacsim_ros공유/미융파_isaacsim_ros공유/mp_matterpak_-ITP-RnD"
OUT = "/home/sehoon/Documents/GitHub/real-manipulation/work/regions"
DY = 7.10481953601125
REGIONS = {  # name: (x0, x1, y0, y1) world
    "top_center": (-11.0, -4.5, 6.8, 9.6), "top_right": (-5.0, 3.0, 6.5, 9.6),
    "right_partition": (0.5, 4.9, 0.5, 9.6), "u_cell": (-10.8, -4.6, -8.0, 0.8),
    "right_mid": (-5.0, 3.0, -4.5, 1.6), "right_low": (-5.0, 3.0, -8.7, -4.0),
    "corridor": (2.6, 4.9, -8.7, 1.0), "bottom_left": (-19.0, -11.0, -8.7, -5.0),
    "left_wall": (-20.8, -19.0, -6.5, 7.5), "left_rows": (-19.0, -11.0, -4.0, 7.5)}
os.makedirs(OUT, exist_ok=True)
model = o3d.io.read_triangle_model(f"{D}/eb9c47770e4941c684c7ede2d1fc5cc6.obj")
for name, (x0, x1, y0, y1) in REGIONS.items():
    box = o3d.geometry.AxisAlignedBoundingBox([x0, y0 - DY, -0.2], [x1, y1 - DY, 2.6])   # OBJ frame, below the ceiling
    r = rendering.OffscreenRenderer(1400, 1000)
    r.scene.set_background([1, 1, 1, 1])
    for mi in model.meshes:
        m = mi.mesh.crop(box)
        if len(m.triangles):
            mat = model.materials[mi.material_idx]; mat.shader = "defaultUnlit"
            r.scene.add_geometry(mi.mesh_name, m, mat)
    grid = o3d.geometry.LineSet()
    pts, lines = [], []
    for x in np.arange(np.ceil(x0), x1 + 1e-6):
        pts += [[x, y0 - DY, 0.01], [x, y1 - DY, 0.01]]; lines.append([len(pts) - 2, len(pts) - 1])
    for y in np.arange(np.ceil(y0), y1 + 1e-6):
        pts += [[x0, y - DY, 0.01], [x1, y - DY, 0.01]]; lines.append([len(pts) - 2, len(pts) - 1])
    grid.points = o3d.utility.Vector3dVector(pts); grid.lines = o3d.utility.Vector2iVector(lines)
    lm = rendering.MaterialRecord(); lm.shader = "unlitLine"; lm.line_width = 1.5; lm.base_color = [1, 0, 0, 1]
    r.scene.add_geometry("grid", grid, lm)
    c = np.array([(x0 + x1) / 2, (y0 + y1) / 2 - DY, 0.5])
    span = max(x1 - x0, y1 - y0)
    r.setup_camera(55.0, c, c + np.array([0.0, -0.55 * span, 0.95 * span]), [0, 0, 1])
    o3d.io.write_image(f"{OUT}/{name}.png", r.render_to_image())
    del r
    print(f"[region] {name} x {x0}..{x1} y {y0}..{y1}")
