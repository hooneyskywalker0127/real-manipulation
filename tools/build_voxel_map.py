# Everything the scan saw, nothing dropped: the MatterPak point cloud as 4 cm voxels (outer faces only), each voxel the
# median colour of its points, as static triangle-mesh colliders in 4 m tiles. Floor, ceiling, walls and pillars come from
# maps/warehouse_clean.usda's exact boxes behind it (tools/build_clean_map.py); only the three robots that stood in the
# warehouse during the scan are left out (the same boxes as tools/cloud_to_splat.py).
#   python tools/build_voxel_map.py [voxel_m]     (graspgenx env)  -> maps/warehouse_voxels.usd
import os
import sys

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V = float(sys.argv[1]) if len(sys.argv) > 1 else 0.04
DY = 7.10481953601125
ROBOTS = [((-3.85, -3.10), (3.85, 4.50)), ((-3.05, -2.30), (-2.45, -0.95)), ((-4.85, -4.35), (-6.65, -5.75))]
FZ = -0.006                                        # measured floor height (extract_layout)

c = np.load(os.path.join(R, "work", "cloud.npy"), mmap_mode="r")
p = np.array(c); p[:, 1] += DY; p[:, 2] -= FZ
keep = (p[:, 2] > V) & (p[:, 2] < 2.85 - V)        # the floor and the ceiling are the clean map's boxes
for (x0, x1), (y0, y1) in ROBOTS:
    keep &= ~((p[:, 0] > x0) & (p[:, 0] < x1) & (p[:, 1] > y0) & (p[:, 1] < y1))
p = p[keep]
lo = p[:, :3].min(0)
ijk = np.floor((p[:, :3] - lo) / V).astype(np.int64)
dims = ijk.max(0) + 2
key = (ijk[:, 0] * dims[1] + ijk[:, 1]) * dims[2] + ijk[:, 2]
order = np.argsort(key)
key, rgb = key[order], p[order, 3:6]
uk, start, cnt = np.unique(key, return_index=True, return_counts=True)
# one voxel per occupied cell with >= 2 points (single stray points are scanner noise), colour = per-cell median
ok = cnt >= 2
uk, start, cnt = uk[ok], start[ok], cnt[ok]
col = np.array([np.median(rgb[s:s + n], 0) for s, n in zip(start, cnt)], np.float32)
vi = np.stack([uk // (dims[1] * dims[2]), (uk // dims[2]) % dims[1], uk % dims[2]], 1)

print(f"[voxel] {len(p)} points -> {len(uk)} voxels of {V * 100:.0f} cm")

# outer faces: a face exists where the neighbour cell is empty
DIRS = [((1, 0, 0), [(1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1)]), ((-1, 0, 0), [(0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0)]),
        ((0, 1, 0), [(0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0)]), ((0, -1, 0), [(0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)]),
        ((0, 0, 1), [(0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]), ((0, 0, -1), [(0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0)])]
lin = lambda s: np.where(s <= 0.04045, s / 12.92, ((s + 0.055) / 1.055) ** 2.4).astype(np.float32)
colour = lin(col / 255.0)
tile_of = np.floor((vi[:, :2] * V + lo[:2]) / 4.0).astype(int)

st = Usd.Stage.CreateNew(os.path.join(R, "maps", "warehouse_voxels.usd"))
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0)
st.SetDefaultPrim(UsdGeom.Xform.Define(st, "/World").GetPrim())
mat = UsdShade.Material.Define(st, "/World/Looks/VoxelColor")
sh = UsdShade.Shader.Define(st, "/World/Looks/VoxelColor/S"); sh.CreateIdAttr("UsdPreviewSurface")
rd = UsdShade.Shader.Define(st, "/World/Looks/VoxelColor/R"); rd.CreateIdAttr("UsdPrimvarReader_float3")
rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rd.ConnectableAPI(), "result")
sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
UsdGeom.Xform.Define(st, "/World/Voxels")
nf_total = 0
for t in np.unique(tile_of, axis=0):
    sel = np.nonzero((tile_of[:, 0] == t[0]) & (tile_of[:, 1] == t[1]))[0]
    pts, cols, idx = [], [], []
    for d, corners in DIRS:
        nb = vi[sel] + d
        nk = (nb[:, 0] * dims[1] + nb[:, 1]) * dims[2] + nb[:, 2]
        face = ~np.isin(nk, uk)
        f = sel[face]
        base = vi[f]
        for cr in corners:
            pts.append(((base + cr) * V + lo).astype(np.float32))
        cols.append(colour[f])
    if not cols or sum(len(x) for x in cols) == 0:
        continue
    nf = sum(len(x) for x in cols)
    P4 = np.stack([np.concatenate(pts[i::4]) for i in range(4)], 1)          # (nf, 4, 3): the 4 corners of each face
    verts = P4.reshape(-1, 3)
    m = UsdGeom.Mesh.Define(st, f"/World/Voxels/t_{t[0] + 10}_{t[1] + 10}")
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(verts))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(nf, 4, np.int32)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(nf * 4, dtype=np.int32)))
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateExtentAttr([Gf.Vec3f(*verts.min(0).tolist()), Gf.Vec3f(*verts.max(0).tolist())])
    m.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex).Set(Vt.Vec3fArray.FromNumpy(np.repeat(np.concatenate(cols), 4, axis=0)))   # RTX reads vertex colours (uniform rendered black)
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.none)
    nf_total += nf
st.GetRootLayer().Save()
print(f"[voxel] maps/warehouse_voxels.usd: {nf_total} faces ({2 * nf_total} triangles), "
      f"{os.path.getsize(os.path.join(R, 'maps', 'warehouse_voxels.usd')) / 1e6:.0f} MB")
