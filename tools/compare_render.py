# Side-by-side render of the same box: the MatterPak OBJ (textured) vs a rebuilt mesh (vertex colours), same camera.
#   python tools/compare_render.py new.ply x0 x1 y0 y1 out.png [eye_x eye_y eye_z]     (MatterPak frame)
import sys

import numpy as np
import open3d as o3d
from open3d.visualization import rendering

D = "/home/sehoon/Documents/GitHub/real-manipulation/Issac_미융파_isaacsim_ros공유/미융파_isaacsim_ros공유/mp_matterpak_-ITP-RnD"
new_p = sys.argv[1]
x0, x1, y0, y1 = (float(a) for a in sys.argv[2:6])
out = sys.argv[6]
box = o3d.geometry.AxisAlignedBoundingBox([x0, y0, -0.5], [x1, y1, 3.5])
old = o3d.io.read_triangle_model(f"{D}/eb9c47770e4941c684c7ede2d1fc5cc6.obj")
new = o3d.io.read_triangle_mesh(new_p).crop(box)
c = np.array([(x0 + x1) / 2, (y0 + y1) / 2, 1.0])
eye = np.array([float(v) for v in sys.argv[7:10]]) if len(sys.argv) > 9 else c + np.array([0.0, 4.0, 2.0])
W, H = 960, 640
imgs = []
for which in ("old", "new"):
    r = rendering.OffscreenRenderer(W, H)
    r.scene.set_background([1, 1, 1, 1])
    r.scene.scene.set_sun_light([0.3, -0.5, -1.0], [1, 1, 1], 60000)
    r.scene.scene.enable_sun_light(True)
    if which == "old":
        for mi in old.meshes:
            m = mi.mesh.crop(box)
            if len(m.triangles):
                mat = old.materials[mi.material_idx]
                mat.shader = "defaultUnlit"
                r.scene.add_geometry(mi.mesh_name, m, mat)
    else:
        mat = rendering.MaterialRecord(); mat.shader = "defaultUnlit"
        r.scene.add_geometry("new", new, mat)
    r.setup_camera(60.0, c, eye, [0, 0, 1])
    imgs.append(np.asarray(r.render_to_image()))
    del r
o3d.io.write_image(out, o3d.geometry.Image(np.ascontiguousarray(np.concatenate(imgs, 1))))
print(f"[compare] {out}: left MatterPak OBJ, right rebuilt ({len(new.triangles)} triangles in the box)")
