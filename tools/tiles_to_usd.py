# work/tiles/*.ply (tools/cloud_to_mesh.py all) -> one Isaac Sim map USD, in the same frame as warehouse_itp_isaac.usd.
# Per tile one Mesh: vertex colours as primvars:displayColor (sRGB -> linear) read by a UsdPreviewSurface, double-sided
# (scan surfaces are one layer thick), static triangle-mesh collider. MatterPak frame + env_itp.usd's +7.1048 m in y.
#   python tools/tiles_to_usd.py            (graspgenx env: pxr + trimesh)
import glob
import os

import numpy as np
import trimesh
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
D = os.path.join(R, "Issac_미융파_isaacsim_ros공유", "미융파_isaacsim_ros공유", "mp_matterpak_-ITP-RnD")
OUT = os.path.join(D, "warehouse_itp_rebuilt.usd")
DY = 7.10481953601125            # env_itp.usd /World/eb9c... xformOp:translate
ROBOTS = [((-3.85, -3.10), (3.85, 4.50)), ((-3.05, -2.30), (-2.45, -0.95)), ((-4.85, -4.35), (-6.65, -5.75))]

st = Usd.Stage.CreateNew(OUT)
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(st, 1.0)
world = UsdGeom.Xform.Define(st, "/World")
st.SetDefaultPrim(world.GetPrim())
root = UsdGeom.Xform.Define(st, "/World/Scan")
root.AddTranslateOp().Set(Gf.Vec3d(0, DY, 0))

mat = UsdShade.Material.Define(st, "/World/Looks/ScanColor")
sh = UsdShade.Shader.Define(st, "/World/Looks/ScanColor/Surface")
sh.CreateIdAttr("UsdPreviewSurface")
sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
rd = UsdShade.Shader.Define(st, "/World/Looks/ScanColor/DisplayColor")
rd.CreateIdAttr("UsdPrimvarReader_float3")
rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rd.ConnectableAPI(), "result")
mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")

tiles = sorted(glob.glob(os.path.join(R, "work", "tiles", "t_*.ply")))
ntri = 0
for f in tiles:
    m = trimesh.load(f, process=False)
    # the scanned robots (same boxes as tools/cloud_to_splat.py ROBOTS, world frame): their triangles above the floor go
    cen = m.triangles_center + [0.0, DY, 0.0]
    gone = np.zeros(len(m.faces), bool)
    for (x0, x1), (y0, y1) in ROBOTS:
        gone |= (cen[:, 0] > x0) & (cen[:, 0] < x1) & (cen[:, 1] > y0) & (cen[:, 1] < y1) & (cen[:, 2] > 0.015)
    if gone.any():
        m.update_faces(~gone); m.remove_unreferenced_vertices()
    if not len(m.faces):
        continue
    name = os.path.splitext(os.path.basename(f))[0]
    mesh = UsdGeom.Mesh.Define(st, f"/World/Scan/{name}")
    v = np.asarray(m.vertices, np.float32)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(m.faces), 3, np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.asarray(m.faces, np.int32).ravel()))
    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(m.vertex_normals, np.float32)))
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateExtentAttr([Gf.Vec3f(*v.min(0).tolist()), Gf.Vec3f(*v.max(0).tolist())])
    srgb = np.asarray(m.visual.vertex_colors, np.float32)[:, :3] / 255.0
    lin = np.where(srgb <= 0.04045, srgb / 12.92, ((srgb + 0.055) / 1.055) ** 2.4).astype(np.float32)
    pv = mesh.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)
    pv.Set(Vt.Vec3fArray.FromNumpy(lin))
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.none)
    ntri += len(m.faces)
st.GetRootLayer().Save()

st = Usd.Stage.Open(OUT)
bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default"]).ComputeWorldBound(st.GetPseudoRoot()).ComputeAlignedRange()
print(f"[usd] {OUT}: {len(tiles)} tiles, {ntri} triangles, {os.path.getsize(OUT) / 1e6:.0f} MB, "
      f"bbox {[round(x, 2) for x in bb.GetMin()]} .. {[round(x, 2) for x in bb.GetMax()]}")
assert 20 < bb.GetSize()[0] < 32 and 15 < bb.GetSize()[1] < 30, bb.GetSize()
