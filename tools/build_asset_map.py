# The warehouse rebuilt from NVIDIA assets at the measured places and sizes (tools/extract_layout.py, point cloud):
#   shelving   openindustrialsteelshelving_a03, one unit per ~1.2 m of the measured row, scaled to the row's length/depth/height,
#              white; boards at the measured levels; what sits in each slot -> crate (container_h01, painted the measured
#              colour), cardboard box (cardbox_a2), white tote (container_e01) or blue KLT, sized to the measured slot fill
#   tables     contemporary_lowfulldesk scaled to the measured top; chairs sedie_chair
#   the rest   measured-colour boxes; irregular clusters as merged rectangles of equal height (not 10 cm cubes)
# Floor, ceiling, walls, pillars: maps/warehouse_clean.usda (exact). Collision: plain boxes of the measured sizes (boards,
# posts, desk top + legs, every item), invisible; the assets are for looks.
#   python tools/build_asset_map.py        (graspgenx env)  -> maps/warehouse_assets.usda
import colorsys
import json
import math
import os

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DY = 7.10481953601125
L = json.load(open(os.path.join(R, "work", "layout.json")))
FZ = L["floor_z"]
PILLARS_X = [(-19.50, -18.60), (-11.35, -10.47), (-3.33, -2.43)]
PILLARS_Y = [(8.58, 9.45), (0.38, 1.29), (-7.75, -6.85)]
ROBOTS = [((-3.85, -3.10), (3.85, 4.50)), ((-3.05, -2.30), (-2.45, -0.95)), ((-4.85, -4.35), (-6.65, -5.75))]
X0, X1, Y0, Y1 = -20.70, 4.85, -8.65, 9.45
A = "../assets/nvidia/"
SP = A + "simready_content/common_assets/props/"
ASSET = {"shelf": SP + "openindustrialsteelshelving_a03/openindustrialsteelshelving_a03.usd",
         "crate": SP + "container_h01/container_h01.usd", "cardbox": SP + "cardbox_a2/cardbox_a2.usd",
         "tote": SP + "tote_c09/tote_c09.usd", "klt": A + "Isaac/5.1/Isaac/Props/KLT_Bin/small_KLT.usd",
         "desk": SP + "contemporary_lowfulldesk/contemporary_lowfulldesk.usd", "chair": SP + "sedie_chair/sedie_chair.usd",
         "workbench": A + "DigitalTwin/Assets/Warehouse/Furnishing/Workbenches/LabWorkbench_A/LabWorkbench_A01_01.usd",
         "cabinet": A + "DigitalTwin/Assets/Warehouse/Furnishing/Cabinets/ClosedIndSteel_A/ClosedIndustrialSteelCabinet_A01_PR_NVD_01.usd",
         "monitor": A + "Isaac/5.1/Isaac/Environments/Office/Props/SM_MonitorPC.usd",
         "pc": A + "Isaac/5.1/Isaac/Environments/Office/Props/SM_PC.usd",
         "officechair": A + "Isaac/5.1/Isaac/Environments/Office/Props/SM_ChairOffice.usd"}

cloud = np.load(os.path.join(R, "work", "cloud.npy"), mmap_mode="r")
P = np.array(cloud[::2]); P[:, 1] += DY; P[:, 2] -= FZ
for (x0, x1), (y0, y1) in ROBOTS:
    P = P[~((P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1))]

OUT = os.path.join(R, "maps", "warehouse_assets.usda")
st = Usd.Stage.CreateNew(OUT)
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0)
st.SetDefaultPrim(UsdGeom.Xform.Define(st, "/World").GetPrim())
for g in ("Look", "Collide"):
    UsdGeom.Xform.Define(st, f"/World/{g}")
UsdGeom.Imageable(st.GetPrimAtPath("/World/Collide")).MakeInvisible()

# asset bounds, measured once (their own stage, metres)
bounds = {}
for k, rel in ASSET.items():
    s = Usd.Stage.Open(os.path.normpath(os.path.join(R, "maps", rel)))
    r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"]).ComputeWorldBound(s.GetPseudoRoot()).ComputeAlignedRange()
    bounds[k] = (np.array(r.GetMin()), np.array(r.GetMax()))

mats = {}
STRETCHABLE = ("shelf", "workbench", "desk")      # furniture whose real size varies; everything else keeps its proportions
skipped = {}


def material(rgb):
    key = tuple(int(v) // 12 for v in rgb)
    if key not in mats:
        path = f"/World/Looks/M{len(mats):03d}"
        m = UsdShade.Material.Define(st, path)
        sh = UsdShade.Shader.Define(st, path + "/S"); sh.CreateIdAttr("UsdPreviewSurface")
        s = np.asarray(rgb, float) / 255.0
        lin = np.where(s <= 0.04045, s / 12.92, ((s + 0.055) / 1.055) ** 2.4)
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*lin))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        mats[key] = m
    return mats[key]


n = [0]


REC, CUR, SHELF = [], [None], [None]


def fits(kind, sx, sy, h):
    """(rot, scale) when the asset can take this size without being stretched out of shape, else None."""
    lo, hi = bounds[kind]; ext = hi - lo; rot = 0.0
    if (ext[0] >= ext[1]) != (sx >= sy):          # the asset's long side along the measured long side
        rot = 90.0; ext = ext[[1, 0, 2]]
    sc = np.array([sx, sy, h]) / ext
    if kind not in STRETCHABLE and (sc.min() < 0.6 or sc.max() > 1.6 or sc.max() / sc.min() > 1.5):
        return None
    return rot, ext


def place(kind, cx, cy, sx, sy, h, yaw, rgb=None, z0=0.0):
    """Record an asset placement (written after overlaps are resolved). False if it would have to be stretched."""
    cx, cy, sx, sy, h, yaw, z0 = (float(v) for v in (cx, cy, sx, sy, h, yaw, z0))
    stack, auto = 1, False
    if kind not in STRETCHABLE:
        # keep the object's own proportions: one uniform scale that fits the measured box; a taller shelf slot is
        # filled by stacking the same object, as the real crates are stacked
        lo, hi = bounds[kind]; ext = hi - lo
        if (ext[0] >= ext[1]) != (sx >= sy):
            ext = ext[[1, 0, 2]]
        sc = min(sx / ext[0], sy / ext[1], h / ext[2])
        if SHELF[0] is not None:
            sc = min(sx / ext[0], sy / ext[1], 1.0)
        if sc < 0.6:
            skipped[kind] = skipped.get(kind, 0) + 1; CUR[0] = None
            return False
        sc = min(sc, 1.6)
        hreq = h
        sx, sy, h = ext[0] * sc, ext[1] * sc, ext[2] * sc
        if SHELF[0] is not None:
            stack = max(1, int(hreq // h))
        auto = True
    elif fits(kind, sx, sy, h) is None:
        skipped[kind] = skipped.get(kind, 0) + 1; CUR[0] = None
        return False
    first = None
    for k in range(stack):
        r = {"kind": kind, "c": [cx, cy], "s": [sx, sy], "h": h, "yaw": yaw, "rgb": rgb, "z0": z0 + k * h, "cols": [],
             "parent": SHELF[0] if kind != "shelf" else None, "clipped": auto}
        REC.append(r); first = first or r
    CUR[0] = None if auto else first                   # proportional objects get colliders from their own box
    if kind == "shelf":
        SHELF[0] = first
    return first


def collide(cx, cy, cz, sx, sy, sz, yaw=0.0):
    c = tuple(float(v) for v in (cx, cy, cz, sx, sy, sz, yaw))
    if CUR[0] is not None:
        CUR[0]["cols"].append(c)
    else:
        write_collider(*c)


def write_collider(cx, cy, cz, sx, sy, sz, yaw=0.0):
    c = UsdGeom.Cube.Define(st, f"/World/Collide/c{n[0]:05d}"); n[0] += 1
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(cx, cy, cz)); x.AddRotateZOp().Set(yaw); x.AddScaleOp().Set(Gf.Vec3f(sx, sy, sz))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())


def write_asset(r):
    kind = r["kind"]; (cx, cy), (sx, sy), h, yaw, z0 = r["c"], r["s"], r["h"], r["yaw"], r["z0"]
    rot, ext = fits(kind, sx, sy, h)
    lo, hi = bounds[kind]
    x = UsdGeom.Xform.Define(st, f"/World/Look/{kind}_{n[0]:04d}"); n[0] += 1
    x.AddTranslateOp().Set(Gf.Vec3d(cx, cy, z0)); x.AddRotateZOp().Set(yaw)
    x.AddScaleOp().Set(Gf.Vec3f(sx / ext[0], sy / ext[1], h / ext[2]))
    inner = UsdGeom.Xform.Define(st, x.GetPath().AppendChild("a"))
    inner.AddRotateZOp().Set(rot)
    inner.AddTranslateOp().Set(Gf.Vec3d(-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]))
    inner.GetPrim().GetReferences().AddReference(ASSET[kind])
    if r["rgb"] is not None:
        UsdShade.MaterialBindingAPI.Apply(x.GetPrim()).Bind(material(r["rgb"]), UsdShade.Tokens.strongerThanDescendants)
    cols = r["cols"]
    if r["clipped"]:                                   # the box changed: colliders follow it
        cols = [(cx, cy, z0 + h - 0.015, sx, sy, 0.03, yaw)] if kind == "workbench" else [(cx, cy, z0 + h / 2, sx, sy, h, yaw)]
    for c in cols:
        write_collider(*c)


def footprint(r):
    """World axis-aligned footprint (x0, x1, y0, y1) of a record (yaw near a multiple of 90 deg)."""
    (cx, cy), (sx, sy) = r["c"], r["s"]
    if round(r["yaw"] / 90.0) % 2:
        sx, sy = sy, sx
    return cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2


def set_footprint(r, x0, x1, y0, y1):
    sx, sy = x1 - x0, y1 - y0
    if round(r["yaw"] / 90.0) % 2:
        sx, sy = sy, sx
    r["c"] = [(x0 + x1) / 2, (y0 + y1) / 2]; r["s"] = [sx, sy]; r["clipped"] = True


def resolve_overlaps():
    """Higher priority first (shelf > cabinet > workbench > the rest); a lower one that overlaps something already kept
    is cut back on the side of the smaller overlap so the two only touch. Only if the cut leaves it stretched out of
    shape is it dropped (the stretched-object rule)."""
    prio = {"shelf": 0, "cabinet": 1, "workbench": 2}
    order = sorted(REC, key=lambda r: (prio.get(r["kind"], 3), -r["s"][0] * r["s"][1]))
    kept = []
    for r in order:
        ok = True
        for _ in range(4):
            moved = False
            rx0, rx1, ry0, ry1 = footprint(r); rz0, rz1 = r["z0"], r["z0"] + r["h"]
            for k in kept:
                if k is r["parent"] or r is k.get("parent"):
                    continue                           # an item and the shelf it sits in
                kx0, kx1, ky0, ky1 = footprint(k); kz0, kz1 = k["z0"], k["z0"] + k["h"]
                ox, oy, oz = min(rx1, kx1) - max(rx0, kx0), min(ry1, ky1) - max(ry0, ky0), min(rz1, kz1) - max(rz0, kz0)
                if ox <= 0.005 or oy <= 0.005 or oz <= 0.005:
                    continue
                if ox <= oy:                           # cut the x side facing k
                    if (rx0 + rx1) / 2 < (kx0 + kx1) / 2: rx1 = kx0
                    else: rx0 = kx1
                else:
                    if (ry0 + ry1) / 2 < (ky0 + ky1) / 2: ry1 = ky0
                    else: ry0 = ky1
                moved = True
            if not moved:
                break
            if rx1 - rx0 < 0.05 or ry1 - ry0 < 0.05:
                ok = False; break
            set_footprint(r, rx0, rx1, ry0, ry1)
        if ok and r["clipped"] and fits(r["kind"], r["s"][0], r["s"][1], r["h"]) is None:
            ok = False
        if ok:
            kept.append(r)
        else:
            skipped[r["kind"]] = skipped.get(r["kind"], 0) + 1
    for r in kept:
        write_asset(r)
    return kept


def flat_box(cx, cy, sx, sy, h, yaw, rgb, z0=0.0):
    c = UsdGeom.Cube.Define(st, f"/World/Look/box_{n[0]:05d}"); n[0] += 1
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(cx, cy, z0 + h / 2)); x.AddRotateZOp().Set(yaw); x.AddScaleOp().Set(Gf.Vec3f(sx, sy, h))
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(material(rgb))
    collide(cx, cy, z0 + h / 2, sx, sy, h, yaw)


def largest_rect(mask):
    """Largest all-True axis-aligned rectangle in a 2D bool array (histogram method): ((i0, i1, j0, j1), area)."""
    nI, nJ = mask.shape; h = np.zeros(nJ, int); best, area = None, 0
    for i in range(nI):
        h = np.where(mask[i], h + 1, 0)
        stack = []
        for j in range(nJ + 1):
            cur = h[j] if j < nJ else 0
            start = j
            while stack and stack[-1][1] >= cur:
                sj, sh = stack.pop()
                if sh * (j - sj) > area:
                    area = sh * (j - sj); best = (i - sh + 1, i, sj, j - 1)
                start = sj
            stack.append((start, cur))
    return best, area


def place_region(rx0, rx1, ry0, ry1, rq, bnd):
    """One merged region of a height band -> the asset that stands there (no plain boxes)."""
    cx, cy, sx, sy = (rx0 + rx1) / 2, (ry0 + ry1) / 2, rx1 - rx0, ry1 - ry0
    h = float(np.percentile(rq[:, 2], 90)); rgb = np.median(rq[:, 3:6], 0); dark = float(np.mean(rgb)) < 100
    k = None
    if bnd >= 3:
        if bnd == 4 and max(sx, sy) >= 1.0 and 0.25 <= min(sx, sy) <= 0.9:
            build_shelf(rq[:, 0] - cx, rq[:, 1] - cy, rq, lambda a_, b_: (cx + a_, cy + b_), sx, sy, h, 0.0); return "shelf"
        k = "cabinet"
        if not place(k, cx, cy, sx, sy, h, 0.0, rgb):
            return "empty"
    elif bnd == 2:
        if max(sx, sy) < 0.8 and dark:
            k = "officechair"
            if not place(k, cx, cy, sx, sy, h, 0.0):
                return "empty"
        else:
            # table top = the most common height of horizontal points 0.6-1.0 m; what stands on it becomes monitors/PCs/boxes
            zz = rq[(rq[:, 2] > 0.55) & (rq[:, 2] < 1.05), 2]
            top = float(np.median(zz)) if len(zz) > 30 else min(h, 0.85)
            hist, e = np.histogram(zz, bins=np.arange(0.55, 1.06, 0.02)) if len(zz) > 30 else (None, None)
            if hist is not None and hist.max() > 0:
                top = float(e[hist.argmax()] + 0.01)
            k = "workbench"; place(k, cx, cy, sx, sy, top, 0.0, (205, 205, 200))
            collide(cx, cy, top - 0.015, sx, sy, 0.03)
            above = rq[rq[:, 2] > top + 0.04]
            if len(above) > 30:
                gx = ((above[:, 0] - rx0) / 0.05).astype(int); gy = ((above[:, 1] - ry0) / 0.05).astype(int)
                from scipy import ndimage
                occ = np.zeros((gx.max() + 1, gy.max() + 1), np.uint8); occ[gx, gy] = 1
                lab, nfound = ndimage.label(occ, structure=np.ones((3, 3)))
                for li in range(1, nfound + 1):
                    sel = lab[gx, gy] == li
                    if sel.sum() < 15:
                        continue
                    o = above[sel]
                    ox0, ox1, oy0, oy1 = o[:, 0].min(), o[:, 0].max() + 0.05, o[:, 1].min(), o[:, 1].max() + 0.05
                    ow, od, oh = ox1 - ox0, oy1 - oy0, float(np.percentile(o[:, 2], 95)) - top
                    if oh < 0.05:
                        continue
                    orgb = np.median(o[:, 3:6], 0)
                    if oh > 0.25 and min(ow, od) < 0.25 and max(ow, od) >= 0.3:
                        ok = "monitor"
                    elif oh > 0.25:
                        ok = "pc"
                    else:
                        ok = item_kind(orgb)
                    if place(ok, (ox0 + ox1) / 2, (oy0 + oy1) / 2, ow, od, oh, 0.0, orgb if ok in ("crate", "tote") else None, z0=top):
                        collide((ox0 + ox1) / 2, (oy0 + oy1) / 2, top + oh / 2, ow, od, oh)
            return k
    else:
        k = item_kind(rgb)
        if not place(k, cx, cy, sx, sy, h, 0.0, rgb if k in ("crate", "tote") else None):
            return "empty"
    collide(cx, cy, h / 2, sx, sy, h)
    return k


def item_kind(rgb):
    h, s, v = colorsys.rgb_to_hsv(*(np.asarray(rgb) / 255.0))
    if s > 0.35 and 0.05 < h < 0.17 and v > 0.45:
        return "crate"                              # yellow / orange plastic crates
    if 0.5 < h < 0.72 and s > 0.3:
        return "klt"                                 # blue bins
    if s > 0.2 and 0.03 < h < 0.12 and v < 0.75:
        return "cardbox"                             # brown cardboard
    if v > 0.7 and s < 0.15:
        return "tote"                                # white boxes
    return "crate"


def frame(b):
    cx, cy = b["centre"]; a = math.radians(b["yaw_deg"]); ca, sa = math.cos(a), math.sin(a)
    d = P[:, :2] - [cx, cy]
    u = d[:, 0] * ca + d[:, 1] * sa; v = -d[:, 0] * sa + d[:, 1] * ca
    m = (np.abs(u) < b["size"][0] / 2) & (np.abs(v) < b["size"][1] / 2) & (P[:, 2] > 0.05) & (P[:, 2] < 2.5)
    return u[m], v[m], P[m], (lambda uu, vv: (cx + uu * ca - vv * sa, cy + uu * sa + vv * ca))


def outside(cx, cy):
    if not (X0 < cx < X1 and Y0 < cy < Y1):
        return True
    return any(x0 - 0.2 < cx < x1 + 0.2 and y0 - 0.2 < cy < y1 + 0.2 for x0, x1 in PILLARS_X for y0, y1 in PILLARS_Y)


def build_shelf(u, v, q, to_w, sx, sy, h, yaw):
    """A shelving row on the rectangle sx x sy (its frame u, v), boards at the measured levels, items in the slots."""
    long_ax = 0 if sx >= sy else 1
    Ln, D = max(sx, sy), min(sx, sy)
    # shelving row: units of ~1.2 m, boards at the measured levels, items in the slots
    hist, e = np.histogram(q[:, 2], bins=np.arange(0.0, h + 0.1, 0.04))
    levels = []
    for i in np.argsort(hist)[::-1]:
        if hist[i] < 0.02 * len(q):
            break
        z = e[i] + 0.02
        if all(abs(z - l) > 0.25 for l in levels):
            levels.append(z)
    levels = sorted(set([0.05] + levels + [h]))
    nunit = max(1, round(Ln / 1.2)); w = Ln / nunit
    along = u if long_ax == 0 else v; across = v if long_ax == 0 else u
    for k in range(nunit):
        t = -Ln / 2 + (k + 0.5) * w
        wx, wy = to_w(t, 0.0) if long_ax == 0 else to_w(0.0, t)
        place("shelf", wx, wy, w if long_ax == 0 else D, D if long_ax == 0 else w, h, yaw, (235, 235, 230))
        for s_ in (-1, 1):                                   # posts
            for s2 in (-1, 1):
                pu, pv = (t + s_ * (w / 2 - 0.02), s2 * (D / 2 - 0.02))
                px, py = to_w(pu, pv) if long_ax == 0 else to_w(pv, pu)
                collide(px, py, h / 2, 0.04, 0.04, h, yaw)
        for z in levels:                                      # boards
            collide(wx, wy, z - 0.01, w if long_ax == 0 else D, D if long_ax == 0 else w, 0.02, yaw)
        POST = 0.05                                            # post width + clearance at each unit end
        inner = w - 2 * POST
        nslot = max(1, round(inner / 0.45)); sw = inner / nslot
        for lo_z, hi_z in zip(levels[:-1], levels[1:]):
            for j in range(nslot):
                a0 = t - w / 2 + POST + j * sw
                m = (along > a0) & (along < a0 + sw) & (q[:, 2] > lo_z + 0.03) & (q[:, 2] < hi_z - 0.04)
                if m.sum() < 40:
                    continue
                ih = min(float(np.percentile(q[m, 2], 95)) - lo_z, hi_z - lo_z - 0.04)   # under the board above
                if ih < 0.06:
                    continue
                irgb = np.median(q[m, 3:6], 0); kind = item_kind(irgb)
                idep = min(D - 0.06, max(0.15, float(np.ptp(across[m]))))
                ac = float(np.clip(np.median(across[m]), -(D - 0.06 - idep) / 2, (D - 0.06 - idep) / 2))   # inside the depth
                iu_, iv_ = (a0 + sw / 2, ac) if long_ax == 0 else (ac, a0 + sw / 2)
                ix, iy = to_w(iu_, iv_)
                isx, isy = (sw - 0.02, idep) if long_ax == 0 else (idep, sw - 0.02)
                if place(kind, ix, iy, isx, isy, ih, yaw, irgb if kind in ("crate", "tote") else None, z0=lo_z):
                    collide(ix, iy, lo_z + ih / 2, isx, isy, ih, yaw)
                counts[kind] = counts.get(kind, 0) + 1
    SHELF[0] = None; CUR[0] = None                          # later placements belong to no shelf
    counts["shelf"] = counts.get("shelf", 0) + nunit


counts = {}
for b in L["boxes"]:
    cx, cy = b["centre"]; sx, sy = b["size"]; h = b["z_top"]; yaw = b["yaw_deg"]
    if outside(cx, cy) or sx * sy < 0.02:
        continue
    u, v, q, to_w = frame(b)
    if len(q) < 50:
        continue
    gu = ((u + sx / 2) / 0.1).astype(int); gv = ((v + sy / 2) / 0.1).astype(int)
    fill = len(set(zip(gu.tolist(), gv.tolist()))) / ((int(sx / 0.1) + 1) * (int(sy / 0.1) + 1))
    rgb = np.median(q[:, 3:6], 0)
    if fill < 0.5 and sx * sy > 1.0:
        # irregular cluster: world-axis 10 cm grid; cells merged into maximal rectangles per HEIGHT BAND (shelving >= 1.6 m,
        # 1.2-1.6, table 0.5-1.2, low); a shelving rectangle gets the shelving builder, the rest one box at its 90th percentile
        gx0, gy0 = q[:, 0].min(), q[:, 1].min()
        ix = ((q[:, 0] - gx0) / 0.1).astype(int); iy = ((q[:, 1] - gy0) / 0.1).astype(int)
        nx, ny = ix.max() + 1, iy.max() + 1
        Hc = np.zeros((nx, ny))
        cell = ix * ny + iy
        order = np.argsort(cell); cs_, st_, ct_ = np.unique(cell[order], return_index=True, return_counts=True)
        for c_, s0, k0 in zip(cs_, st_, ct_):
            if k0 >= 8:
                Hc[c_ // ny, c_ % ny] = np.percentile(q[order[s0:s0 + k0], 2], 95)
        # three bands (low < 0.5, table 0.5-1.2, tall >= 1.2); each band's mask closed over small gaps, then taken apart
        # largest rectangle first; pieces under 0.2 m^2 are not furniture
        from scipy import ndimage
        for bnd, (blo, bhi) in ((4, (1.2, 9)), (2, (0.5, 1.2)), (1, (0.05, 0.5))):
            mask = (Hc >= blo) & (Hc < bhi)
            mask = ndimage.binary_closing(mask, np.ones((3, 3))) & (Hc > 0.05)
            while True:
                best, area = largest_rect(mask)
                if area * 0.01 < 0.2:
                    break
                i0, i1, j0, j1 = best
                mask[i0:i1 + 1, j0:j1 + 1] = False
                rx0, rx1 = gx0 + i0 * 0.1, gx0 + (i1 + 1) * 0.1; ry0, ry1 = gy0 + j0 * 0.1, gy0 + (j1 + 1) * 0.1
                rm = (q[:, 0] >= rx0) & (q[:, 0] < rx1) & (q[:, 1] >= ry0) & (q[:, 1] < ry1)
                if rm.sum() < 20:
                    continue
                kk = place_region(rx0, rx1, ry0, ry1, q[rm], bnd)
                counts[kk] = counts.get(kk, 0) + 1
        counts["cluster"] = counts.get("cluster", 0) + 1
        continue
    long_ax = 0 if sx >= sy else 1
    Ln, D = max(sx, sy), min(sx, sy)
    if h > 1.6 and Ln > 1.0:
        build_shelf(u, v, q, to_w, sx, sy, h, yaw)
    elif 0.5 < h < 1.3:
        x0_, x1_, y0_, y1_ = q[:, 0].min(), q[:, 0].max(), q[:, 1].min(), q[:, 1].max()
        kk = place_region(x0_, x1_, y0_, y1_, q, 2)
        counts[kk] = counts.get(kk, 0) + 1
    else:
        bnd = int(np.digitize([h], [0.05, 0.5, 1.2, 1.6])[0])
        x0_, x1_, y0_, y1_ = q[:, 0].min(), q[:, 0].max(), q[:, 1].min(), q[:, 1].max()
        kk = place_region(x0_, x1_, y0_, y1_, q, bnd)
        counts[kk] = counts.get(kk, 0) + 1

CUR[0] = None
kept = resolve_overlaps()
st.GetRootLayer().Save()
print(f"[assets] {len(REC)} placements, {len(kept)} written after overlap cuts; {OUT}: {n[0]} prims, {len(mats)} colours, {counts}; left empty (would be stretched): {skipped}")
