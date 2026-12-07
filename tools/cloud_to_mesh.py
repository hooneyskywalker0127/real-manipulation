# Rebuild the warehouse mesh from the MatterPak point cloud (cloud.xyz, ~19M coloured points, ~1 cm) instead of the
# decimated MatterPak OBJ (0.5M faces for the whole floor: shelves come out melted). Screened Poisson per tile, trimmed
# to the measured points (no invented surface where the scanner saw nothing), coloured from the nearest point.
# Normals: PCA on the cloud, oriented by the MatterPak mesh's own face normals (the cloud has none).
# Frame: the MatterPak frame (OBJ / cloud.xyz); env_itp.usd adds +7.1048 m in y, applied when the USD is written.
#   python tools/cloud_to_mesh.py tile x0 x1 y0 y1 out.ply      one tile (MatterPak frame)
import sys

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

D = "/home/sehoon/Documents/GitHub/real-manipulation/Issac_미융파_isaacsim_ros공유/미융파_isaacsim_ros공유/mp_matterpak_-ITP-RnD"
VOX = 0.02          # Poisson cell (the cloud is ~1 cm; the mesh is decimated to 10% after, so 2 cm loses nothing kept)
TRIM = 0.02         # a mesh vertex farther than this from every measured point is not kept
MARGIN = 0.15       # tiles overlap by this so Poisson has support at the seam; cropped back after
SEAM = 0.02         # kept overlap past the tile edge (v1: a 4 m grid of light cracks on the floor in Isaac)


CACHE = "/home/sehoon/Documents/GitHub/real-manipulation/work/cloud.npy"


def load_cloud_box(x0, x1, y0, y1):
    import os
    if os.path.exists(CACHE):
        c = np.load(CACHE, mmap_mode="r")
        m = (c[:, 0] > x0) & (c[:, 0] < x1) & (c[:, 1] > y0) & (c[:, 1] < y1)
        return np.asarray(c[m])
    return load_cloud_box_text(x0, x1, y0, y1)


def load_cloud_box_text(x0, x1, y0, y1):
    """cloud.xyz rows "x y z r g b" inside the box (numpy, chunked: the file is 0.8 GB)."""
    out = []
    for ch in _chunks():
        m = (ch[:, 0] > x0) & (ch[:, 0] < x1) & (ch[:, 1] > y0) & (ch[:, 1] < y1)
        out.append(ch[m])
    return np.concatenate(out)


def _chunks(rows=2_000_000):
    import pandas as pd
    for df in pd.read_csv(f"{D}/cloud.xyz", sep=" ", header=None, dtype=np.float32, chunksize=rows):
        yield df.to_numpy()


REF = "/home/sehoon/Documents/GitHub/real-manipulation/work/ref_normals.npy"


def ref_normals():
    """MatterPak face centroids + normals, cached (each tile process loading the textured OBJ took 4 GB of RAM)."""
    import os
    if os.path.exists(REF):
        a = np.load(REF)
        return a[:, :3], a[:, 3:]
    m = o3d.io.read_triangle_mesh(f"{D}/eb9c47770e4941c684c7ede2d1fc5cc6.obj")
    m.compute_triangle_normals()
    c = np.asarray(m.vertices)[np.asarray(m.triangles)].mean(1)
    np.save(REF, np.concatenate([c, np.asarray(m.triangle_normals)], 1).astype(np.float32))
    return c, np.asarray(m.triangle_normals)


def tile(pts, x0, x1, y0, y1, ref_c, ref_n, depth=None, keep_frac=0.30):
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts[:, :3].astype(np.float64)))
    pc.colors = o3d.utility.Vector3dVector(pts[:, 3:6].astype(np.float64) / 255.0)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.04, max_nn=30))
    # orient each normal like the nearest MatterPak face (faces point to the side the scanner saw)
    near = (ref_c[:, 0] > x0 - 1) & (ref_c[:, 0] < x1 + 1) & (ref_c[:, 1] > y0 - 1) & (ref_c[:, 1] < y1 + 1)
    rc, rn = ref_c[near], ref_n[near]
    n = np.asarray(pc.normals).copy()
    p = np.asarray(pc.points)
    _, j = cKDTree(rc).query(p, workers=6)
    n[(n * rn[j]).sum(1) < 0] *= -1
    pc.normals = o3d.utility.Vector3dVector(n)
    span = max(x1 - x0, y1 - y0, float(p[:, 2].max() - p[:, 2].min())) + 2 * MARGIN
    depth = depth or int(np.ceil(np.log2(span / VOX)))
    import time
    t = time.time()
    mesh, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=depth, n_threads=6)
    print(f"[time] poisson depth {depth}: {time.time() - t:.0f} s, {len(mesh.triangles)} tri", flush=True)
    # trim: keep only what lies on measured points, and only this tile's own box
    v = np.asarray(mesh.vertices)
    d = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(v)).compute_point_cloud_distance(pc))
    mesh.remove_vertices_by_mask(d >= TRIM)
    c = np.asarray(mesh.vertices)[np.asarray(mesh.triangles)].mean(1)     # crop by centroid: neighbours meet, no seam
    e = SEAM      # neighbours overlap by this, so their independent Poisson surfaces leave no crack between them
    mesh.remove_triangles_by_mask(~((c[:, 0] >= x0 - e) & (c[:, 0] < x1 + e) & (c[:, 1] >= y0 - e) & (c[:, 1] < y1 + e)))
    mesh.remove_unreferenced_vertices()
    if keep_frac < 1.0 and len(mesh.triangles):
        mesh = mesh.simplify_quadric_decimation(max(1, int(len(mesh.triangles) * keep_frac)))
    # colour from the nearest measured point
    _, j = cKDTree(p).query(np.asarray(mesh.vertices), workers=6)
    mesh.vertex_colors = o3d.utility.Vector3dVector(np.asarray(pc.colors)[j])
    mesh.compute_vertex_normals()
    return mesh, depth


if __name__ == "__main__" and sys.argv[1] == "cache":        # cloud.xyz -> work/cloud.npy (float32 x y z r g b), once
    np.save(CACHE, np.concatenate(list(_chunks())))
    print(f"[cache] {CACHE}")




def _run_tile(args):
    x0, x1, y0, y1, out = args
    import os
    if os.path.exists(out):
        return out, -1
    pts = load_cloud_box(x0 - MARGIN, x1 + MARGIN, y0 - MARGIN, y1 + MARGIN)
    if len(pts) < 1000:
        return out, 0
    rc, rn = _REF
    mesh, _ = tile(pts, x0, x1, y0, y1, rc, rn)
    o3d.io.write_triangle_mesh(out, mesh)
    return out, len(mesh.triangles)


_REF = None
if __name__ == "__main__" and sys.argv[1] == "all":        # every 4 m tile, NPROC at a time -> work/tiles/*.ply
    import multiprocessing as mp
    import os
    import time
    T, NPROC = 4.0, int(sys.argv[2]) if len(sys.argv) > 2 else 4
    c = np.load(CACHE, mmap_mode="r")
    lo, hi = c[:, :2].min(0), c[:, :2].max(0)
    os.makedirs("work/tiles", exist_ok=True)
    jobs = [(x, x + T, y, y + T, f"work/tiles/t_{i}_{j}.ply")
            for i, x in enumerate(np.arange(lo[0], hi[0], T)) for j, y in enumerate(np.arange(lo[1], hi[1], T))]
    _REF = ref_normals()                                   # fork: shared with the workers
    t0 = time.time()
    with mp.get_context("fork").Pool(NPROC) as pool:
        for k, (out, n) in enumerate(pool.imap_unordered(_run_tile, jobs)):
            print(f"[all] {k + 1}/{len(jobs)} {out} {n} triangles, {time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__" and sys.argv[1] == "tile":       # one tile, its own process (xargs -P; a fork pool deadlocked)
    _REF = ref_normals()
    out, n = _run_tile((*(float(a) for a in sys.argv[2:6]), sys.argv[6]))
    print(f"[tile] {out} {n} triangles", flush=True)
