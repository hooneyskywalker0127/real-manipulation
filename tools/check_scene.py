# CPU check of scenes/warehouse_ffw_sg2.usda (pxr only, no Isaac/GPU): it composes, every file resolves, the map is
# Z-up metres with colliders, the robot stands on the floor at its spot, and the sensors carry the real-robot values.
#   python tools/check_scene.py
import math
import os

from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
scene = os.path.join(R, "scenes", "warehouse_ffw_sg2.usda")
st = Usd.Stage.Open(scene)
_, assets, unresolved = UsdUtils.ComputeAllDependencies(scene)
assert [str(u) for u in unresolved] in ([], ["OmniPBR.mdl"]), unresolved    # OmniPBR ships with Isaac Sim (kit/mdl/core/Base)
assert UsdGeom.GetStageUpAxis(st) == "Z" and UsdGeom.GetStageMetersPerUnit(st) == 1.0

bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
robot = bc.ComputeWorldBound(st.GetPrimAtPath("/World/FFW_SG2")).ComputeAlignedRange()
wh = bc.ComputeWorldBound(st.GetPrimAtPath("/World/Warehouse")).ComputeAlignedRange()
assert abs(robot.GetMin()[2]) < 0.01 and 1.55 < robot.GetMax()[2] < 1.65, robot          # wheels on z 0, 1.613 m tall
assert wh.Contains(robot.GetMidpoint())
cols = sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in Usd.PrimRange(st.GetPrimAtPath("/World/Warehouse")))
meshes = sum(p.IsA(UsdGeom.Mesh) for p in Usd.PrimRange(st.GetPrimAtPath("/World/Warehouse")))
assert cols == meshes > 0, (cols, meshes)

base = "/World/FFW_SG2/ffw_sg2_follower"


def fov(path):
    c = UsdGeom.Camera(st.GetPrimAtPath(path))
    f, h, v = c.GetFocalLengthAttr().Get(), c.GetHorizontalApertureAttr().Get(), c.GetVerticalApertureAttr().Get()
    return 2 * math.degrees(math.atan(h / 2 / f)), 2 * math.degrees(math.atan(v / 2 / f)), h / v


hh, hv, ha = fov(f"{base}/head_link2/zed/cam_head")
assert abs(hh - 85) < 0.1 and abs(hv - 54.3) < 0.1 and abs(ha - 672 / 376) < 1e-3, (hh, hv, ha)
for s in ("l", "r"):
    side = "left" if s == "l" else "right"
    wh_, wv, wa = fov(f"{base}/arm_{s}_link7/camera_{s}_bottom_screw_frame/camera_{s}_link/cam_wrist_{side}")
    assert abs(wh_ - 87) < 0.1 and abs(wa - 424 / 240) < 1e-3, (wh_, wv, wa)
    p = st.GetPrimAtPath(f"{base}/world/lidar_{s}_link/lidar_{s}")
    g = lambda n: p.GetAttribute(n).Get()
    assert g("omni:sensor:Core:scanRateBaseHz") == 30 and g("omni:sensor:Core:patternFiringRateHz") / 30 == 1440   # 0.25 deg
    assert g("omni:sensor:Core:farRangeM") == 25 and abs(g("omni:sensor:Core:rangeAccuracyM") - 0.02) < 1e-6
    assert tuple(round(x, 4) for x in g("cyclo:lidar:azimuthRangeRad")) == (-2.3562, 2.3562)                       # 270 deg
print(f"[scene] ok: {len(assets)} files, warehouse {cols} colliders, robot at {[round(v, 2) for v in robot.GetMidpoint()]} "
      f"z {robot.GetMin()[2]:.3f}..{robot.GetMax()[2]:.3f}, head {hh:.1f}x{hv:.1f} deg, wrist {wh_:.1f}x{wv:.1f} deg, "
      f"lidar 30 Hz 0.25 deg 25 m")
