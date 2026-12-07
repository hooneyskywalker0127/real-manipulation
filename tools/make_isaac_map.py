# The Matterport warehouse scan (mp_matterpak_-ITP-RnD/env_itp.usd) as a map Isaac Sim can open as-is.
# env_itp.usd says upAxis Y, metersPerUnit 0.01, but its geometry is the MatterPak OBJ's: Z up, 1 unit = 1 m (readme.pdf).
# Opened directly, Isaac lays it on its side and at 1/100 of a metre-scale robot. This writes a flattened copy next to it
# (the textures are ./textures/*.jpg, relative) with the stage metadata fixed and every mesh a static triangle-mesh collider.
# CPU only (pxr), the original is not touched.
#   python tools/make_isaac_map.py            -> .../mp_matterpak_-ITP-RnD/warehouse_itp_isaac.usd
import os
import sys

from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdUtils

D = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                 "Issac_미융파_isaacsim_ros공유", "미융파_isaacsim_ros공유", "mp_matterpak_-ITP-RnD")
src, out = os.path.join(D, "env_itp.usd"), os.path.join(D, "warehouse_itp_isaac.usd")

layer = Usd.Stage.Open(src).Flatten()
st = Usd.Stage.Open(layer)
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(st, 1.0)
st.SetDefaultPrim(st.GetPrimAtPath("/World"))
data = dict(layer.customLayerData)
data.pop("cameraSettings", None)        # Y-up viewport cameras from the authoring session
data.pop("omni_layer", None)            # points at ./env_itp.usd
layer.customLayerData = data
n = 0
for p in st.Traverse():
    if p.IsA(UsdGeom.Mesh):
        UsdPhysics.CollisionAPI.Apply(p)
        UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr(UsdPhysics.Tokens.none)   # static: exact triangles
        n += 1
layer.Export(out)

# check: reopen, metadata, extent in metres, colliders, every texture resolves
st = Usd.Stage.Open(out)
bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"]).ComputeWorldBound(st.GetPseudoRoot()).ComputeAlignedRange()
size = bb.GetMax() - bb.GetMin()
_, assets, unresolved = UsdUtils.ComputeAllDependencies(out)
cols = sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in st.Traverse())
print(f"[map] {out}\n  up {UsdGeom.GetStageUpAxis(st)}, mpu {UsdGeom.GetStageMetersPerUnit(st)}, "
      f"size {size[0]:.1f} x {size[1]:.1f} x {size[2]:.2f} m, z {bb.GetMin()[2]:.2f}..{bb.GetMax()[2]:.2f}, "
      f"{cols}/{n} mesh colliders, {len(assets)} textures, unresolved {[str(u) for u in unresolved]}")
assert UsdGeom.GetStageUpAxis(st) == "Z" and UsdGeom.GetStageMetersPerUnit(st) == 1.0
assert 20 < size[0] < 30 and 15 < size[1] < 30 and 2 < size[2] < 4, size     # the scan is a ~26 x 22 m room, 2.9 m high
assert cols == n > 0 and len(assets) == 72
assert [str(u) for u in unresolved] in ([], ["OmniPBR.mdl"])                   # OmniPBR.mdl ships with Isaac Sim (Kit core MDL)
