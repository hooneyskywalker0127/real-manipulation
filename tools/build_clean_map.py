# A clean map of the warehouse built from measurements (not a reconstruction): floor, ceiling, walls, the 9 pillars,
# shelving (posts + boards at the measured levels), tables (top + legs) and the rest as boxes or 10 cm height blocks,
# each at its measured place, size, height and colour (MatterPak point cloud, tools/extract_layout.py). Every part is a
# Cube with a static collider. World frame = the scan map USDs.
#   python tools/build_clean_map.py     (graspgenx env: pxr)  -> maps/warehouse_clean.usda
import json
import math
import os

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DY = 7.10481953601125
L = json.load(open(os.path.join(R, "work", "layout.json")))
FZ = L["floor_z"]
X0, X1, Y0, Y1 = -20.70, 4.85, -8.65, 9.45          # wall lines (extract_layout: 1.9-2.5 m point peaks)
CEIL = 2.85                                          # top of the scan
PILLARS_X = [(-19.50, -18.60), (-11.35, -10.47), (-3.33, -2.43)]
PILLARS_Y = [(8.58, 9.45), (0.38, 1.29), (-7.75, -6.85)]
ROBOTS = [((-3.85, -3.10), (3.85, 4.50)), ((-3.05, -2.30), (-2.45, -0.95)), ((-4.85, -4.35), (-6.65, -5.75))]

cloud = np.load(os.path.join(R, "work", "cloud.npy"), mmap_mode="r")
P = np.array(cloud[::2]); P[:, 1] += DY; P[:, 2] -= FZ


def lin(rgb):                                        # sRGB 0-255 -> linear 0-1 (displayColor)
    s = np.asarray(rgb, float) / 255.0
    return tuple(np.where(s <= 0.04045, s / 12.92, ((s + 0.055) / 1.055) ** 2.4))


def colour_in(x0, x1, y0, y1, z0, z1):
    m = (P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1) & (P[:, 2] > z0) & (P[:, 2] < z1)
    return np.median(P[m, 3:6], 0) if m.sum() > 20 else np.array([180, 180, 180])


st = Usd.Stage.CreateNew(os.path.join(R, "maps", "warehouse_clean.usda"))
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0)
st.SetDefaultPrim(UsdGeom.Xform.Define(st, "/World").GetPrim())
UsdGeom.Xform.Define(st, "/World/Map")
mats = {}


def material(rgb):
    key = tuple(int(v) // 8 for v in rgb)            # colours within 8/255 share a material
    if key not in mats:
        path = f"/World/Looks/C{len(mats):03d}"
        m = UsdShade.Material.Define(st, path)
        sh = UsdShade.Shader.Define(st, path + "/S"); sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*lin(rgb)))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        mats[key] = m
    return mats[key]


n_parts = [0]


def box(group, cx, cy, cz, sx, sy, sz, rgb, yaw=0.0):
    """An axis-aligned (in its own yaw) solid box, centre and full size in metres."""
    UsdGeom.Xform.Define(st, f"/World/Map/{group}")
    c = UsdGeom.Cube.Define(st, f"/World/Map/{group}/b{n_parts[0]:05d}"); n_parts[0] += 1
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(cx, cy, cz))
    if yaw:
        x.AddRotateZOp().Set(yaw)
    x.AddScaleOp().Set(Gf.Vec3f(sx, sy, sz))
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(material(rgb))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())


T = 0.15
floor_rgb = colour_in(X0, X1, Y0, Y1, -0.02, 0.02)
box("Floor", (X0 + X1) / 2, (Y0 + Y1) / 2, -0.025, X1 - X0 + 2 * T, Y1 - Y0 + 2 * T, 0.05, floor_rgb)
box("Ceiling", (X0 + X1) / 2, (Y0 + Y1) / 2, CEIL + 0.025, X1 - X0 + 2 * T, Y1 - Y0 + 2 * T, 0.05, colour_in(X0, X1, Y0, Y1, CEIL - 0.1, CEIL + 0.1))
for name, (cx, cy, sx, sy), probe in [
        ("WallLeft", (X0 - T / 2, (Y0 + Y1) / 2, T, Y1 - Y0 + 2 * T), (X0 - 0.1, X0 + 0.1, Y0, Y1)),
        ("WallRight", (X1 + T / 2, (Y0 + Y1) / 2, T, Y1 - Y0 + 2 * T), (X1 - 0.1, X1 + 0.1, Y0, Y1)),
        ("WallBottom", ((X0 + X1) / 2, Y0 - T / 2, X1 - X0, T), (X0, X1, Y0 - 0.1, Y0 + 0.1)),
        ("WallTop", ((X0 + X1) / 2, Y1 + T / 2, X1 - X0, T), (X0, X1, Y1 - 0.1, Y1 + 0.1)),
        ("Partition", (2.80 + 0.05, (1.8 + Y1) / 2, 0.1, Y1 - 1.8), (2.7, 2.9, 1.8, Y1))]:
    box(name, cx, cy, CEIL / 2, sx, sy, CEIL, colour_in(*probe, 1.0, 2.5))
for (x0, x1) in PILLARS_X:
    for (y0, y1) in PILLARS_Y:
        box("Pillars", (x0 + x1) / 2, (y0 + y1) / 2, CEIL / 2, x1 - x0, y1 - y0, CEIL, colour_in(x0 - 0.05, x1 + 0.05, y0 - 0.05, y1 + 0.05, 0.3, 2.5))


def in_pillar_or_out(cx, cy):
    if not (X0 < cx < X1 and Y0 < cy < Y1):
        return True
    if any(x0 - 0.2 < cx < x1 + 0.2 and y0 - 0.2 < cy < y1 + 0.2 for x0, x1 in PILLARS_X for y0, y1 in PILLARS_Y):
        return True
    return any(x0 < cx < x1 and y0 < cy < y1 for (x0, x1), (y0, y1) in ROBOTS)


def local_points(b):
    """Points of this object in its own frame (u along size[0], v along size[1])."""
    cx, cy = b["centre"]; a = math.radians(b["yaw_deg"])
    d = P[:, :2] - [cx, cy]
    u = d[:, 0] * math.cos(a) + d[:, 1] * math.sin(a); v = -d[:, 0] * math.sin(a) + d[:, 1] * math.cos(a)
    m = (np.abs(u) < b["size"][0] / 2) & (np.abs(v) < b["size"][1] / 2) & (P[:, 2] > 0.05) & (P[:, 2] < 2.5)
    return u[m], v[m], P[m]


counts = {"shelf": 0, "table": 0, "box": 0, "blocks": 0}
for b in L["boxes"]:
    cx, cy = b["centre"]; sx, sy = b["size"]; h = b["z_top"]; yaw = b["yaw_deg"]
    if in_pillar_or_out(cx, cy) or sx * sy < 0.02:
        continue
    u, v, q = local_points(b)
    if len(q) < 50:
        continue
    # how much of the footprint is occupied (10 cm cells): a solid object fills its rectangle, a cluster of things does not
    gu = ((u + sx / 2) / 0.1).astype(int); gv = ((v + sy / 2) / 0.1).astype(int)
    nu, nv = max(1, int(sx / 0.1) + 1), max(1, int(sy / 0.1) + 1)
    fill = len(set(zip(gu.tolist(), gv.tolist()))) / (nu * nv)
    a = math.radians(yaw); ca, sa = math.cos(a), math.sin(a)
    to_w = lambda uu, vv: (cx + uu * ca - vv * sa, cy + uu * sa + vv * ca)
    if fill < 0.5 and sx * sy > 1.0:
        # irregular cluster: 10 cm height blocks (95th percentile height, median colour per cell)
        for (iu, iv) in set(zip(gu.tolist(), gv.tolist())):
            m = (gu == iu) & (gv == iv)
            if m.sum() < 8:
                continue
            hz = float(np.percentile(q[m, 2], 95))
            wx, wy = to_w(-sx / 2 + (iu + 0.5) * 0.1, -sy / 2 + (iv + 0.5) * 0.1)
            box("Clutter", wx, wy, hz / 2, 0.1, 0.1, hz, np.median(q[m, 3:6], 0), yaw)
        counts["blocks"] += 1
        continue
    rgb = np.median(q[:, 3:6], 0)
    long_ax = 0 if sx >= sy else 1
    if h > 1.6 and max(sx, sy) > 1.0:
        # shelving: boards where the height histogram peaks (horizontal surfaces collect points), posts every <= 1.0 m
        hist, e = np.histogram(q[:, 2], bins=np.arange(0.0, h + 0.1, 0.04))
        levels = []
        for i in np.argsort(hist)[::-1]:
            z = e[i] + 0.02
            if hist[i] < 0.02 * len(q):
                break
            if all(abs(z - l) > 0.25 for l in levels):
                levels.append(z)
        levels = sorted(levels + [h])
        for z in levels:
            box("Shelves", cx, cy, z - 0.01, sx, sy, 0.02, rgb, yaw)
        L_ = max(sx, sy); n_post = max(2, int(math.ceil(L_ / 1.0)) + 1)
        for k in range(n_post):
            t = -L_ / 2 + k * L_ / (n_post - 1)
            for s_ in (-1, 1):
                pu, pv = (t, s_ * (sy / 2 - 0.02)) if long_ax == 0 else (s_ * (sx / 2 - 0.02), t)
                wx, wy = to_w(pu, pv)
                box("Shelves", wx, wy, h / 2, 0.04, 0.04, h, rgb, yaw)
        counts["shelf"] += 1
    elif 0.5 < h < 1.1 and sx * sy > 0.4:
        box("Tables", cx, cy, h - 0.015, sx, sy, 0.03, np.median(q[q[:, 2] > h - 0.06, 3:6], 0) if (q[:, 2] > h - 0.06).sum() > 10 else rgb, yaw)
        for su in (-1, 1):
            for sv in (-1, 1):
                wx, wy = to_w(su * (sx / 2 - 0.04), sv * (sy / 2 - 0.04))
                box("Tables", wx, wy, (h - 0.03) / 2, 0.04, 0.04, h - 0.03, np.array([90, 90, 90]), yaw)
        counts["table"] += 1
    else:
        box("Boxes", cx, cy, h / 2, sx, sy, h, rgb, yaw)
        counts["box"] += 1

for k, light in enumerate([(x, y) for x in range(-19, 5, 4) for y in range(-7, 10, 4)]):
    d = UsdGeom.Xform.Define(st, f"/World/Lights/L{k:02d}")
    from pxr import UsdLux
    # sphere lights: a disk light only shines down, so every vertical face (shelves, boxes) came out black
    dl = UsdLux.SphereLight.Define(st, f"/World/Lights/L{k:02d}/sphere")
    dl.CreateIntensityAttr(60000); dl.CreateRadiusAttr(0.15)
    UsdGeom.Xformable(dl).AddTranslateOp().Set(Gf.Vec3d(light[0], light[1], CEIL - 0.25))
st.GetRootLayer().Save()
print(f"[clean] maps/warehouse_clean.usda: {n_parts[0]} boxes, {len(mats)} colours; shelves {counts['shelf']}, tables {counts['table']}, "
      f"boxes {counts['box']}, block clusters {counts['blocks']}")
