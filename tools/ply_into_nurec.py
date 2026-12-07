# Put a 3DGS .ply into a NuRec USDZ that 3DGRUT's transcode already produced (the template), so a new PLY needs no new
# transcode run. The payload layout is read off the official output, not guessed: each Gaussian array is the PLY's
# pre-activation values as float16, row-major (positions x y z, rotations rot_0..3, scales, densities = opacity,
# features_albedo = f_dc, features_specular = f_rest feature-major), n_active_features int64.
#   python tools/ply_into_nurec.py check <template.usdz> <same.ply>      -> rebuilt payload byte-identical to the template
#   python tools/ply_into_nurec.py write <template.usdz> <new.ply> <out.usdz>
import gzip
import io
import sys
import zipfile

import msgpack
import numpy as np
from plyfile import PlyData

G = ".gaussians_nodes.gaussians."


def load(usdz):
    z = zipfile.ZipFile(usdz)
    name = [n for n in z.namelist() if n.endswith(".nurec")][0]
    raw = gzip.decompress(z.read(name))
    return z, name, raw, msgpack.unpackb(raw, raw=False)


def fill(d, ply):
    v = PlyData.read(ply)["vertex"]
    n = len(v["x"])
    f16 = lambda cols: np.stack([np.asarray(v[c], np.float32) for c in cols], 1).astype(np.float16)
    rest = [p.name for p in v.properties if p.name.startswith("f_rest_")]
    spec = f16(sorted(rest, key=lambda s: int(s.split("_")[-1])))
    spec = spec.reshape(n, 3, -1).transpose(0, 2, 1).reshape(n, -1)            # channel-major -> feature-major
    arrays = {"positions": f16(["x", "y", "z"]), "rotations": f16(["rot_0", "rot_1", "rot_2", "rot_3"]),
              "scales": f16(["scale_0", "scale_1", "scale_2"]), "densities": f16(["opacity"]),
              "features_albedo": f16(["f_dc_0", "f_dc_1", "f_dc_2"]), "features_specular": spec,
              "extra_signal": np.zeros((n, 0), np.float16)}
    sd = d["nre_data"]["state_dict"]
    for k, a in arrays.items():
        sd[G + k] = np.ascontiguousarray(a).tobytes()
        sd[G + k + ".shape"] = list(a.shape)
    pos = arrays["positions"].astype(np.float32)
    return d, pos.min(0), pos.max(0)


if sys.argv[1] == "check":
    z, name, raw, d = load(sys.argv[2])
    d2, _, _ = fill(msgpack.unpackb(raw, raw=False), sys.argv[3])
    same = msgpack.packb(d2) == raw
    print(f"[check] rebuilt payload {'IDENTICAL to' if same else 'DIFFERS from'} the transcode output ({len(raw)} bytes)")
    sys.exit(0 if same else 1)

if sys.argv[1] == "write":
    z, name, raw, d = load(sys.argv[2])
    d, lo, hi = fill(d, sys.argv[3])
    out = sys.argv[4]
    buf = io.BytesIO()
    with gzip.GzipFile(fileobj=buf, mode="wb", compresslevel=0) as f:   # as the exporter writes it
        f.write(msgpack.packb(d))
    with zipfile.ZipFile(out, "w", zipfile.ZIP_STORED) as zo:              # USDZ: stored, files in the template's order
        for info in z.infolist():
            data = z.read(info.filename)
            if info.filename == name:
                data = buf.getvalue()
            elif info.filename.endswith("gauss.usda"):
                t = data.decode()
                lo3, hi3 = ", ".join(f"{x:.6f}" for x in lo), ", ".join(f"{x:.6f}" for x in hi)
                import re
                t = re.sub(r"float3\[\] extent = \[\([^]]*\)\]", f"float3[] extent = [({lo3}), ({hi3})]", t)
                t = re.sub(r"omni:nurec:crop:maxBounds = \([^)]*\)", f"omni:nurec:crop:maxBounds = ({hi3})", t)
                t = re.sub(r"omni:nurec:crop:minBounds = \([^)]*\)", f"omni:nurec:crop:minBounds = ({lo3})", t)
                data = t.encode()
            zo.writestr(info, data)
    print(f"[write] {out}: {len(d['nre_data']['state_dict'][G + 'positions.shape'] and d['nre_data']['state_dict'][G + 'positions.shape'])} "
          f"positions shape {d['nre_data']['state_dict'][G + 'positions.shape']}, bounds {lo.round(2)} .. {hi.round(2)}")
