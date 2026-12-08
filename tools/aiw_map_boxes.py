# The Nav2 map as obstacles for the ARM plan (cuRobo extra_collision cuboids, base_link frame).
#   python tools/aiw_map_boxes.py X Y YAW_DEG TABLE_TOP_Z      robot pose in the map, height of the table top
# prints one JSON list. Two kinds:
#   - the painted desk / rack rectangles (maps/aiw_261202/map_glim_desk, docs/fetch_nav_pipeline.md 3): solid from the
#     floor to just under the table top (the desk) or 1.8 m (the rack, height not measured). The camera only gives
#     cuRobo the slab of table it SEES; this adds the near edge and everything under the top (12/04: the arm came up
#     through it).
#   - every other occupied map cell within REACH of the robot (walls, crates): 0.2 m tiles, 1.8 m tall.
# Nothing is placed closer than KEEP to base_link (the map pose is off by 0.1-0.2 m at the desk; a box inside the
# robot's own body would make every plan fail).
import json, math, os, sys
import numpy as np, yaml
from PIL import Image
R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAP = os.path.join(R, "maps", "aiw_261202", "map_glim_desk.yaml")
RECTS = [("map_desk", 1.97, 3.60, -1.17, 0.83, None), ("map_rack", 0.80, 1.97, -0.65, 0.83, 1.8)]   # x0 x1 y0 y1 height
GROW, KEEP, REACH, TILE, TALL = float(os.environ.get("MAP_GROW", "0.12")), 0.32, 1.3, 0.2, 1.8
x, y, yaw, top = float(sys.argv[1]), float(sys.argv[2]), math.radians(float(sys.argv[3])), float(sys.argv[4])
c, s = math.cos(yaw), math.sin(yaw)
to_base = lambda px, py: ((px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c)
q = [math.cos(-yaw / 2), 0.0, 0.0, math.sin(-yaw / 2)]          # a map-aligned box seen from base_link (wxyz)
out = []
for name, x0, x1, y0, y1, h in RECTS:
    x0, x1, y0, y1 = x0 - GROW, x1 + GROW, y0 - GROW, y1 + GROW
    h = top if h is None else h          # up to the table top itself: 3 cm lower let a plan skim the real surface (12/04, bottle)
    nx, ny = min(max(x, x0), x1), min(max(y, y0), y1); d = math.hypot(nx - x, ny - y)      # nearest point of the box
    sx = sy = 0.0
    if d < KEEP:                                                                          # push it out to KEEP
        ux, uy = ((nx - x) / d, (ny - y) / d) if d > 1e-6 else (c, s); sx, sy = ux * (KEEP - d), uy * (KEEP - d)
    bx, by = to_base((x0 + x1) / 2 + sx, (y0 + y1) / 2 + sy)
    out.append({"type": "cuboid", "name": name, "dims": [round(x1 - x0, 3), round(y1 - y0, 3), round(h, 3)],
                "pose": [round(bx, 3), round(by, 3), round(h / 2, 3)] + [round(v, 5) for v in q]})
m = yaml.safe_load(open(MAP)); res = m["resolution"]; ox, oy = m["origin"][:2]
img = np.array(Image.open(os.path.join(os.path.dirname(MAP), m["image"])).convert("L")); H = img.shape[0]
rr, cc = np.nonzero(img < 100); px = ox + (cc + 0.5) * res; py = oy + (H - 1 - rr + 0.5) * res
keep = np.hypot(px - x, py - y) < REACH
for _, x0, x1, y0, y1, _ in RECTS: keep &= ~((px > x0 - GROW) & (px < x1 + GROW) & (py > y0 - GROW) & (py < y1 + GROW))
bx, by = to_base(px[keep], py[keep])
tiles = {(int(math.floor(a / TILE)), int(math.floor(b / TILE))) for a, b in zip(bx, by)}
n = 0
for i, j in sorted(tiles):
    cx, cy = (i + 0.5) * TILE, (j + 0.5) * TILE
    if math.hypot(cx, cy) < KEEP + TILE: continue
    out.append({"type": "cuboid", "name": f"map_wall_{n}", "dims": [TILE, TILE, TALL], "pose": [round(cx, 3), round(cy, 3), TALL / 2, 1.0, 0.0, 0.0, 0.0]}); n += 1
# Behind the robot: never. What stands there in this room is open underneath like the desk (the lidar sees only
# its legs, so the map has dots, not a wall) -- the user's rule, 12/04: the arm has nowhere to go behind the base.
BACK = float(os.environ.get("ARM_BACK_LIMIT", "0.45"))          # m behind base_link (the base's own rear is 0.40)
out.append({"type": "cuboid", "name": "map_behind", "dims": [1.5, 3.0, TALL], "pose": [-BACK - 0.75, 0.0, TALL / 2, 1.0, 0.0, 0.0, 0.0]})
print(json.dumps(out))
