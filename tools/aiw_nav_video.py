# The Nav2 half of the drive, the way RViz shows it, as a 1080x1080 top-down video from tools/aiw_nav_record.py's log: the
# saved map (unknown grey / free white / occupied black), Nav2's local costmap on it (inflation blue -> purple, lethal red),
# the lidar hits, the global plan (green), the trail, the robot's 0.4 m footprint and the goal. One frame per 1/30 s of the
# simulated clock: the video holds the frames from just before the robot first moves to just after it stops, and
# OUT.mp4.range.json says which frames of Isaac's full.mp4 (30 fps, simulated time) those are, [a, b).
#
#   python3 tools/aiw_nav_video.py LOG.jsonl OUT.mp4 GOAL_X GOAL_Y GOAL_YAW [--frames N] [--map maps/nav2/map.yaml]
#   python3 tools/aiw_nav_video.py --demo OUT.mp4        a made-up drive over the real map, to see the picture without Isaac
import argparse
import heapq
import json
import math
import os
import subprocess

import cv2
import numpy as np

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIZE, RADIUS, FPS = 1080, 0.4, 30
FREE, UNK, OCC = (242, 242, 242), (150, 150, 150), (25, 25, 25)


def load_map(path):
    y = dict(l.split(": ", 1) for l in open(path).read().splitlines() if ": " in l)
    img = cv2.imread(os.path.join(os.path.dirname(path), y["image"].strip()), 0)[::-1]      # row 0 = lowest y
    ox, oy = [float(v) for v in y["origin"].strip("[] ").split(",")[:2]]
    return img, float(y["resolution"]), ox, oy


class View:
    """World metres <-> pixels of a square window of the map."""
    def __init__(self, x0, y0, size):
        self.x0, self.y0, self.s = x0, y0, SIZE / size
    def px(self, x, y):
        return int(round((x - self.x0) * self.s)), int(round(SIZE - (y - self.y0) * self.s))


def base_image(m, v):
    img, res, ox, oy = m
    rgb = np.empty(img.shape + (3,), np.uint8)
    rgb[:] = UNK; rgb[img == 254] = FREE; rgb[img == 0] = OCC
    # window in map cells, then scaled to SIZE
    c0, r0 = (v.x0 - ox) / res, (v.y0 - oy) / res
    n = SIZE / v.s / res
    M = np.float32([[1 / (n / SIZE), 0, -c0 / (n / SIZE)], [0, -1 / (n / SIZE), (r0 + n) / (n / SIZE)]])
    return cv2.warpAffine(rgb, M, (SIZE, SIZE), flags=cv2.INTER_NEAREST, borderValue=UNK)


def draw_frame(base, v, rows, i, goal, trail, plan, cm, text):
    f = base.copy()
    row = rows[i]
    if cm:                                         # Nav2's local costmap: inflation, obstacles; a window in the odom frame
        a = np.array(cm["data"], np.int16).reshape(cm["h"], cm["w"])
        col = np.zeros(a.shape + (3,), np.uint8)
        t = np.clip(a / 252.0, 0, 1)[..., None]
        col[:] = (np.array([255, 120, 40]) * (1 - t) + np.array([140, 40, 200]) * t).astype(np.uint8)     # BGR blue -> purple
        col[a >= 253] = (0, 0, 230)
        tx, ty, th = row.get("mo", [0.0, 0.0, 0.0])
        c, s_, r_, sc = math.cos(th), math.sin(th), cm["res"], v.s
        ox, oy = cm["ox"] + 0.5 * r_, cm["oy"] + 0.5 * r_
        M = np.float32([[sc * r_ * c, -sc * r_ * s_, sc * (tx + c * ox - s_ * oy - v.x0)],
                        [-sc * r_ * s_, -sc * r_ * c, SIZE - sc * (ty + s_ * ox + c * oy - v.y0)]])
        warp = lambda im: cv2.warpAffine(im, M, (SIZE, SIZE), flags=cv2.INTER_NEAREST)
        al = warp((a > 0).astype(np.float32) * 0.4)[..., None]
        f = (f.astype(np.float32) * (1 - al) + warp(col).astype(np.float32) * al).astype(np.uint8)
    if len(plan) > 1:
        cv2.polylines(f, [np.array([v.px(*p) for p in plan], np.int32)], False, (0, 170, 0), 4, cv2.LINE_AA)
    if len(trail) > 1:
        cv2.polylines(f, [np.array([v.px(*p) for p in trail], np.int32)], False, (255, 80, 0), 3, cv2.LINE_AA)
    x, y, yaw = row["pose"]
    sc = row.get("scan")
    if sc:                                          # the merged /scan is in base_link
        ranges, a0, da = sc
        for k, r in enumerate(ranges):
            if r > 0:
                a = yaw + a0 + k * da
                cv2.circle(f, v.px(x + r * math.cos(a), y + r * math.sin(a)), 2, (0, 0, 255), -1)
    gx, gy, gyaw = goal
    cv2.circle(f, v.px(gx, gy), int(RADIUS * v.s), (0, 150, 0), 3, cv2.LINE_AA)
    cv2.arrowedLine(f, v.px(gx, gy), v.px(gx + 0.7 * math.cos(gyaw), gy + 0.7 * math.sin(gyaw)), (0, 150, 0), 4, cv2.LINE_AA, tipLength=0.3)
    cv2.circle(f, v.px(x, y), int(RADIUS * v.s), (200, 80, 0), 3, cv2.LINE_AA)
    cv2.arrowedLine(f, v.px(x, y), v.px(x + 0.6 * math.cos(yaw), y + 0.6 * math.sin(yaw)), (200, 80, 0), 4, cv2.LINE_AA, tipLength=0.3)
    f[:30 * len(text) + 16] = (f[:30 * len(text) + 16] * 0.35).astype(np.uint8)       # dark strip behind the words
    for k, (s, c) in enumerate(text):
        cv2.putText(f, s, (16, 32 + 30 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.68, c, 2, cv2.LINE_AA)
    return f


def render(log, out, goal, mapfile, frames=None):
    rows = [json.loads(l) for l in open(log)] if isinstance(log, str) else log
    m = load_map(mapfile)
    moving = [r["t"] for r in rows if abs(r["vel"][0]) + abs(r["vel"][1]) + abs(r["vel"][2]) > 0.01]
    fa = max(0, int((moving[0] - 1.0) * FPS)) if moving else 0
    fb = int((rows[-1]["t"] + 0.5) * FPS)
    t0 = fa / FPS
    n = frames or fb - fa
    json.dump([fa, fa + n], open(out + ".range.json", "w"))
    xs = [r["pose"][0] for r in rows] + [goal[0]]; ys = [r["pose"][1] for r in rows] + [goal[1]]
    size = max(max(xs) - min(xs), max(ys) - min(ys)) + 6.0
    v = View((min(xs) + max(xs)) / 2 - size / 2, (min(ys) + max(ys)) / 2 - size / 2, size)
    base = base_image(m, v)
    ts = np.array([r["t"] for r in rows])
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{SIZE}x{SIZE}",
                          "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", out], stdin=subprocess.PIPE)
    plan, cm, trail, dist, k_prev = [], None, [], 0.0, -1
    for i in range(n):
        k = min(int(np.searchsorted(ts, t0 + i / FPS, side="right")) - 1, len(rows) - 1)
        k = max(k, 0)
        for j in range(k_prev + 1, k + 1):          # plan / costmap / trail from every row up to this frame
            plan = rows[j].get("plan", plan); cm = rows[j].get("cm", cm)
            trail.append(rows[j]["pose"][:2])
        k_prev = k
        x, y = rows[k]["pose"][:2]
        left = math.hypot(goal[0] - x, goal[1] - y)
        vx, vy, wz = rows[k].get("vel", [0, 0, 0])
        text = [("Nav2  (saved map, odometry, NavFn plan, Regulated Pure Pursuit)", (255, 255, 255)),
                (f"t {i / FPS:5.1f} s   to goal {left:4.2f} m   cmd_vel {math.hypot(vx, vy):.2f} m/s  {wz:+.2f} rad/s", (255, 255, 255)),
                ("green plan   blue driven   red dots lidar   costmap blue-purple, red = lethal", (255, 255, 255))]
        text = [(s, c) for s, c in text]
        p.stdin.write(draw_frame(base, v, rows, k, goal, trail, plan, cm, text).tobytes())
    p.stdin.close(); p.wait()
    print(f"[aiw_nav_video] {out}: {n} frames")


def demo_rows(mapfile, start=(-7.0, 3.5, 0.0), goal=(-2.68, -2.87, 0.0)):
    """A fake drive for looking at the picture: Dijkstra over the map's free cells (0.5 m clear), driven at 0.5 m/s, with a
    ray-cast scan and a costmap window of the same map."""
    img, res, ox, oy = load_map(mapfile)
    occ = (img == 0).astype(np.uint8)
    dist = cv2.distanceTransform(1 - occ, cv2.DIST_L2, 5) * res
    safe = (img == 254) & (dist > 0.5)
    cell = lambda x, y: (int((y - oy) / res), int((x - ox) / res))
    s, g = cell(*start[:2]), cell(*goal[:2])
    D, par, pq = {s: 0.0}, {}, [(0.0, s)]
    while pq:
        c, u = heapq.heappop(pq)
        if u == g:
            break
        if c > D[u]:
            continue
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                w = (u[0] + di, u[1] + dj)
                if (di or dj) and safe[w] and c + math.hypot(di, dj) < D.get(w, 1e9):
                    D[w] = c + math.hypot(di, dj); par[w] = u; heapq.heappush(pq, (D[w], w))
    path, u = [], g
    while u != s:
        path.append(u); u = par[u]
    path = [(ox + (j + .5) * res, oy + (i + .5) * res) for i, j in path[::-1]]
    plan = [list(p) for p in path[::6]] + [list(goal[:2])]
    rows, x, y, yaw, t, k = [], start[0], start[1], start[2], 0.0, 0
    ang = np.arange(480) * (2 * math.pi / 480) - math.pi
    while k < len(path):
        tx, ty = path[min(k + 8, len(path) - 1)]
        if math.hypot(tx - x, ty - y) < 0.1:
            k += 8; continue
        yaw += max(-0.05, min(0.05, (math.atan2(ty - y, tx - x) - yaw + math.pi) % (2 * math.pi) - math.pi))
        x += 0.5 * 0.1 * math.cos(yaw); y += 0.5 * 0.1 * math.sin(yaw); t += 0.1
        k = max(k, int(np.argmin([math.hypot(px - x, py - y) for px, py in path[k:k + 40]])) + k)
        rng = np.zeros(480, np.float32)
        for a_i, a in enumerate(ang):                # ray-cast the map, 10 m
            for r in np.arange(0.1, 10, 0.1):
                ci, cj = cell(x + r * math.cos(yaw + a), y + r * math.sin(yaw + a))
                if not (0 <= ci < img.shape[0] and 0 <= cj < img.shape[1]) or img[ci, cj] == 0:
                    rng[a_i] = r; break
        row = {"t": t, "pose": [x, y, yaw], "vel": [0.5, 0, 0], "scan": [rng.tolist(), -math.pi, 2 * math.pi / 480]}
        ci, cj = cell(x - 1.5, y - 1.5)
        win = (np.minimum(255, 253 * (dist[ci:ci + 60, cj:cj + 60] < 0.4) + 120 * (dist[ci:ci + 60, cj:cj + 60] < 0.9)))
        row["cm"] = {"ox": ox + cj * res, "oy": oy + ci * res, "res": res, "w": 60, "h": 60, "data": win.flatten().tolist()}
        row["plan"] = plan
        rows.append(row)
        if len(rows) > 3000:
            break
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("a"); ap.add_argument("b", nargs="?")
    ap.add_argument("gx", type=float, nargs="?"); ap.add_argument("gy", type=float, nargs="?"); ap.add_argument("gyaw", type=float, nargs="?")
    ap.add_argument("--frames", type=int)
    ap.add_argument("--map", default=os.path.join(R, "maps", "nav2", "map.yaml"))
    ap.add_argument("--demo", action="store_true")
    a = ap.parse_args()
    if a.demo:
        render(demo_rows(a.map), a.a, (-2.68, -2.87, 0.0), a.map)
    else:
        render(a.a, a.b, (a.gx, a.gy, a.gyaw), a.map, a.frames)
