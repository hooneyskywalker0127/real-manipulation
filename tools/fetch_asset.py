# Download an NVIDIA asset-server USD with everything it needs (sub-layers, references, payloads, textures, MDLs) into
# assets/nvidia/, keeping the server's relative layout so its relative paths still resolve, then print its size.
#   python tools/fetch_asset.py <server path under Assets/> ...     (graspgenx env: pxr)
#   e.g. simready_content/common_assets/props/box_a01/box_a01.usd
import os
import posixpath
import sys
import urllib.request

from pxr import Sdf, Usd, UsdGeom, UsdUtils

B = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/"
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets", "nvidia")


def get(rel):
    dst = os.path.join(OUT, rel)
    if os.path.exists(dst):
        return True
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    try:
        urllib.request.urlretrieve(B + urllib.request.quote(rel), dst)
        return True
    except Exception:
        return False


def fetch(rel):
    if not get(rel):
        print(f"[fetch] missing {rel}"); return None
    for _ in range(8):                                 # dependencies of dependencies
        _, _, unresolved = UsdUtils.ComputeAllDependencies(os.path.join(OUT, rel))
        new = 0
        for u in map(str, unresolved):
            if "thumbnail_rigs" in u or u.startswith(("http", "omniverse:")) or (u.endswith(".mdl") and "/" not in u):
                continue                               # thumbnails; core MDLs (OmniPBR.mdl ...) ship with Isaac Sim
            r = os.path.relpath(u, OUT) if u.startswith(OUT) else posixpath.normpath(posixpath.join(posixpath.dirname(rel), u))
            if not os.path.exists(os.path.join(OUT, r)) and get(r):
                new += 1
        # MDL files import sibling modules (import .::OmniUe4Base) that USD dependency analysis does not see
        import glob, re
        for mdl in glob.glob(os.path.join(OUT, os.path.dirname(rel), "**", "*.mdl"), recursive=True) + \
                glob.glob(os.path.join(OUT, os.path.dirname(os.path.dirname(rel)), "Materials", "*.mdl")):
            for mod in re.findall(r"import\s+\.::(\w+)", open(mdl, errors="ignore").read()):
                r = os.path.relpath(os.path.join(os.path.dirname(mdl), mod + ".mdl"), OUT)
                if not os.path.exists(os.path.join(OUT, r)) and get(r):
                    new += 1
        if not new:
            break
    return os.path.join(OUT, rel)


for rel in sys.argv[1:]:
    p = fetch(rel)
    if not p:
        continue
    st = Usd.Stage.Open(p)
    r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"]).ComputeWorldBound(st.GetPseudoRoot()).ComputeAlignedRange()
    s = (r.GetMax() - r.GetMin()) * UsdGeom.GetStageMetersPerUnit(st)
    _, _, un = UsdUtils.ComputeAllDependencies(p)
    print(f"[fetch] {rel}: {s[0]:.3f} x {s[1]:.3f} x {s[2]:.3f} m, up {UsdGeom.GetStageUpAxis(st)}, mpu {UsdGeom.GetStageMetersPerUnit(st)}, "
          f"unresolved {[str(u) for u in un if 'thumbnail' not in str(u)][:3]}")
