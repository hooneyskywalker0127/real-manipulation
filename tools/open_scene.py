# Open scenes/warehouse_ffw_sg2.usda in the Isaac Sim window (GUI). Press Play to run physics; close the window to quit.
#   python tools/open_scene.py            (env_isaaclab, Isaac Sim 5.1)
import os

from isaacsim import SimulationApp

app = SimulationApp({"headless": False, "width": 1600, "height": 900})

import omni.usd  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402

import sys  # noqa: E402

scene = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else \
    os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scenes", "warehouse_ffw_sg2.usda")
omni.usd.get_context().open_stage(scene)
for _ in range(10):
    app.update()
import sys as _s; _task = "task" in scene
set_camera_view(eye=([-3.9, -4.6, 1.9] if _task else [-10.0, 3.5, 1.7]), target=([-2.2, -3.0, 0.8] if _task else [-7.0, 3.5, 0.8]))   # task: behind-right of the AI Worker, over the desk
print(f"[open_scene] {scene} open", flush=True)
if os.environ.get("CAPTURE"):          # CAPTURE=out.png: the viewport after 120 frames (a check that does not need eyes)
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    for _ in range(120):
        app.update()
    capture_viewport_to_file(get_active_viewport(), os.environ["CAPTURE"])
    for _ in range(10):
        app.update()
    print(f"[open_scene] captured {os.environ['CAPTURE']}", flush=True)
while app.is_running():
    app.update()
app.close()
