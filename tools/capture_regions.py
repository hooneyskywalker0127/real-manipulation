# Headless Isaac captures of the Gaussian scan (scenes/warehouse_ffw_sg2_splat.usda) over each region, looking down at an
# angle, to identify the objects there. No window.
#   python tools/capture_regions.py         -> work/regions/splat_<name>.png
import os

from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "width": 1600, "height": 1000})
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REGIONS = {"top_center": (-11.0, -4.5, 6.8, 9.6), "top_right": (-5.0, 3.0, 6.5, 9.6), "right_partition": (0.5, 4.9, 0.5, 9.6),
           "u_cell": (-10.8, -4.6, -8.0, 0.8), "right_mid": (-5.0, 3.0, -4.5, 1.6), "right_low": (-5.0, 3.0, -8.7, -4.0),
           "corridor": (2.6, 4.9, -8.7, 1.0), "bottom_left": (-19.0, -11.0, -8.7, -5.0),
           "left_wall": (-20.8, -19.0, -6.5, 7.5), "left_rows": (-19.0, -11.0, -4.0, 7.5)}
omni.usd.get_context().open_stage(os.path.join(R, "scenes", "warehouse_ffw_sg2_splat.usda"))
st = omni.usd.get_context().get_stage()
st.GetPrimAtPath("/World/FFW_SG2").SetActive(False)
for _ in range(30):
    app.update()
os.makedirs(os.path.join(R, "work", "regions"), exist_ok=True)
for name, (x0, x1, y0, y1) in REGIONS.items():
    c = np.array([(x0 + x1) / 2, (y0 + y1) / 2, 0.6]); span = max(x1 - x0, y1 - y0)
    eye = np.array([c[0], c[1] - 0.55 * span, 2.4])                          # under the 2.85 m ceiling
    cam = rep.create.camera(position=tuple(eye), look_at=tuple(c), focal_length=14.0)
    rp = rep.create.render_product(cam, (1600, 1000))
    ann = rep.AnnotatorRegistry.get_annotator("rgb"); ann.attach([rp])
    for _ in range(40):
        app.update()
    rep.orchestrator.step(rt_subframes=8)
    img = ann.get_data()
    Image.fromarray(np.asarray(img)[..., :3]).save(os.path.join(R, "work", "regions", f"splat_{name}.png"))
    ann.detach(); rp.destroy()
    print(f"[capture] {name}", flush=True)
app.close()
