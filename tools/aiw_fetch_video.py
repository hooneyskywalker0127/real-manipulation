# One explained video of a finished real-robot "fetch" run (tools/fetch_nav.py: scene graph -> Nav2 -> camera-guided
# stand correction -> C-RADIO -> GraspGenX -> cuRobo -> Nav2 back), in the look of tools/aiw_explain_video.py's videos:
# black cards with the sentence, the scene graph, what C-RADIO found, what GraspGenX proposed and cuRobo planned, and the
# run itself as two panes (left: the filmed front view; right: a top-down Nav2 picture drawn from the recorded topics
# while driving, the head camera while picking) with numbered captions.
# Everything is read from files on this PC (no ROS, nothing is sent anywhere). Every number on screen comes from the
# run's logs / data; the only hand-set values are the speed-up factors below and RUN_DIR/video.json:
#   {"sentence": "Bring me ...",   the sentence on the title card
#    "phone_late": 0.4,            s: the phone's recording really began this long after its creation_time, on the robot's
#                                  clock (found by eye: the frame where the fingers start to close vs /joint_states)
#    "youtube_txt": "...txt",      optional name of the title/description file (default youtube_title_description.txt)
#    "earlier_miss": "run_name"}   optional: a sibling run whose grasp came up empty, told in one line on the end card
#
#   python3 tools/aiw_fetch_video.py RUN_DIR FRONT_VIDEO OUT_DIR TITLE
# RUN_DIR: video.json, fetch.log, run.log, e2e.log, go1.log, go2.log, look*/, capture/, grasps.json, trajectory.json, env.yaml and
#          extract/ (nav.npz, frames/, frames.csv from tools/aiw_bag_extract.py; their times are the robot's clock)
# writes OUT_DIR/TITLE.mp4 and OUT_DIR/<youtube_txt>; the pieces stay in RUN_DIR/video_tmp/.
# PIECES=p3,p6 python3 ... re-renders only those pieces (the others are reused from video_tmp/).
import datetime
import json
import math
import os
import re
import subprocess
import sys

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

RUN, FRONT, OUT_DIR, TITLE = os.path.abspath(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4]
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
T = os.path.join(RUN, "video_tmp")
os.makedirs(T, exist_ok=True)
OUT = os.path.join(OUT_DIR, TITLE + ".mp4")
ONLY = [p for p in os.environ.get("PIECES", "").split(",") if p]

CFG = json.load(open(os.path.join(RUN, "video.json")))
SENTENCE, PHONE_LATE = CFG["sentence"], CFG["phone_late"]
SP_DRIVE, SP_LOOK, SP_ARM, SP_BACK = 2, 3, 3, 2      # speed-up factors, printed on screen
MAPF = os.path.join(REPO, "maps", "aiw_261202", "map_glim_desk.yaml")
DSG = os.path.join(REPO, "scene_graph_261202", "dsg_tabletop_inventory.json")
FOOT = (-0.40, 0.22, -0.30, 0.30)                    # base_link footprint x0 x1 y0 y1
FB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FR = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FK = "/usr/share/fonts/truetype/nanum/NanumSquareRoundB.ttf"
W, H, FPS = 1920, 1080, 30
PW, PH, PY0 = 960, 540, 250                          # the two panes
GREY = (170, 170, 170)


def font(size, f=FB):
    return ImageFont.truetype(f, size)


def read(name):
    return open(os.path.join(RUN, name), errors="ignore").read()


# ------------------------------------------------------------------ what the run says about itself
fetch, runlog, e2e = read("fetch.log"), read("run.log"), read("e2e.log")
nav = np.load(os.path.join(RUN, "extract", "nav.npz"), allow_pickle=True)
POSE, VEL, JS = nav["pose"], nav["vel"], nav["js"]
POSE[:, 3] = np.unwrap(POSE[:, 3])
DAY = datetime.datetime.fromtimestamp(POSE[0, 0]).replace(hour=0, minute=0, second=0, microsecond=0)


def clock(hms):                       # "14:21:25" on the PC -> epoch seconds (PC and robot clocks agree within ~1 s here)
    h, m, s = [int(v) for v in hms.split(":")]
    return (DAY + datetime.timedelta(hours=h, minutes=m, seconds=s)).timestamp()


def hms(t):
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S")


def pose_at(t):
    return [float(np.interp(t, POSE[:, 0], POSE[:, k])) for k in (1, 2, 3)]


obj_name, ox_, oy_, oz_ = re.search(r"object (.+?) at map \(([-\d.]+), ([-\d.]+)\), z ([-\d.]+)", read("go1.log")).groups()
OBJ = (float(ox_), float(oy_), float(oz_))
m = re.search(r"approach pose \(([-\d.]+), ([-\d.]+)\) facing ([-\d.]+) deg, path ([\d.]+) m", read("go1.log"))
APPROACH, PATH1 = (float(m.group(1)), float(m.group(2)), math.radians(float(m.group(3)))), m.group(4)
SHORT = re.search(r"\(scene graph, ([\d.]+) m\)", fetch).group(1)
m = re.search(r"-> pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\), path ([\d.]+) m", read("go2.log"))
SPOT, PATH2 = (float(m.group(1)), float(m.group(2)), math.radians(float(m.group(3)))), m.group(4)
WANT = re.search(r"\(wanted ([-\d.]+), ([-\d.]+)\)", fetch).groups()
LOOK_T = [clock(v) for v in re.findall(r"\[(\d\d:\d\d:\d\d)\] \[2b\] look \d", fetch)]
SEEN = [(clock(a), b, c) for a, b, c in re.findall(r"\[(\d\d:\d\d:\d\d)\]     seen at ([-\d.]+), ([-\d.]+)", fetch)]
ALIGN = re.findall(r"-> turn ([-\d.]+) deg, drive ([-\d.]+) m\nrobot \(.*?\) -> \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)", fetch)
NL = len(SEEN)                        # looks; every look but the last is followed by a correction drive
assert len(LOOK_T) == NL == len(ALIGN) + 1
m = re.search(r"\[back\] Nav2 to the waiting place[\s\S]*?-> pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\), path ([\d.]+) m", fetch)
HOME, PATHB = (float(m.group(1)), float(m.group(2)), math.radians(float(m.group(3)))), m.group(4)
m = re.search(r"\[back\] Nav2 to the way point[\s\S]*?-> pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\), path ([\d.]+) m", fetch)
VIA_TXT = f"{m.group(4)} m to a way point in the corridor ({m.group(1)}, {m.group(2)}), then " if m else ""   # grasp-spot json "return_via"
m = re.search(r"\[(\d\d:\d\d:\d\d)\] \[5\] hold it out\n\[aiw_present\] now .*? -> \[(.*?)\] in (\d+) s\n\[aiw_present\] done, error_code 0", fetch)
PRESENT = (clock(m.group(1)), m.group(2), int(m.group(3))) if m else None        # the object held out after the drive back

# the drives, from /cmd_vel: near the object, the grasp spot, the corrections, back. A drive is every burst of wheel
# commands that starts inside its step of fetch.log (Nav2 may pause inside one drive)
mv = VEL[(np.abs(VEL[:, 1]) + np.abs(VEL[:, 2])) > 1e-3, 0]
cut = np.where(np.diff(mv) > 1.5)[0]
BURSTS = list(zip([mv[0]] + list(mv[cut + 1]), list(mv[cut]) + [mv[-1]]))


def drive(a, b):
    bs = [x for x in BURSTS if a <= x[0] < b]
    return bs[0][0], bs[-1][1]


T_STEP2, T_STEPB = (clock(re.search(rf"\[(\d\d:\d\d:\d\d)\] \[{k}\] Nav2", fetch).group(1)) for k in ("2", "back"))
GO1, GO2, BACK = drive(0, T_STEP2), drive(T_STEP2, LOOK_T[0]), drive(T_STEPB, 9e18)
LEGS = [GO1, GO2] + [drive(SEEN[k][0], LOOK_T[k + 1]) for k in range(NL - 1)] + [BACK]
_spot = json.load(open(os.path.join(REPO, "config", "aiw_nav", f"grasp_spot_{obj_name}.json")))["note"]
SPOT_COMPUTED = _spot.startswith("NOT taught by hand")          # else: taught once by hand
MINPX = re.search(r"MINPX=(\d+)", _spot)                        # C-RADIO's minimum region size, if the run changed it
SPEED_TXT = re.search(r"speed (\d/\d)", fetch).group(1)

QUERY, AGAINST = re.search(r"\[text\] '([^']+)' wins \d+ px against \[(.*?)\]", runlog).groups()
AGAINST = "/".join(re.findall(r"'([^']+)'", AGAINST))
m = re.search(r"^FOUND obj_lang (\d+) ([-\d.]+) ([-\d.]+) ([-\d.]+)", runlog, re.M)
FOUND_PX, FOUND = m.group(1), m.groups()[1:]
grown = re.search(r"--pad-px \d+: \+\d+ px on (\d+) px", runlog).group(1)
FOUND_P = re.search(rf"p=([\d.]+), on 'table' \(gap [-+\d.]+ m, {grown} px grown\)", runlog).group(1)
N_GEN = re.search(r"Collision filter: (\d+)/(\d+) grasps clear of the scene", runlog).groups()
N_RET, CONF_LO, CONF_HI = re.search(r"GraspGen returned (\d+) grasps; conf range \[([\d.]+), ([\d.]+)\]", runlog).groups()
N_OK, N_MESH = re.search(r"Gripper-mesh check: (\d+) of (\d+) grasps", runlog).groups()
ZBAND = re.search(r"Height filter \(fingertips at (\d+)-(\d+)% of the object's ([\d.]+) m\): (\d+)/(\d+) grasps", runlog)
STRAT, A_CM, LIFT_CM = re.search(r"plan_grasp succeeded with strategy: (\w+) \(a=(\d+), lift=(\d+)\)", runlog).groups()
N_BOX, BOX_NAMES, LOWEST = re.search(r"\[check\] (\d+) obstacle boxes \((.*?)\); lowest point of the arm on the way ([\d.]+) m", runlog).groups()
assert "[check] clear of every box" in runlog
N_PTS, EXE_S = re.search(r"\[aiw_ros_execute\] (\d+) points, ([\d.]+) s", runlog).groups()
N_GOAL1 = int(re.search(r"approach \+ close \+ hold: (\d+) points", runlog).group(1))
GRIP_RAD, GRIP_CMD = re.search(r"gripper_r_joint1 ([\d.]+) rad after closing to ([\d.]+)", runlog).groups()
CARRY = re.search(r"segment carry: \d+ waypoints \(to \[(.*?)\]\)", runlog).group(1)
SEGS = [(n, int(k)) for n, k in re.findall(r"(\w+)=(\d+)", re.search(r"Segments: (.*)", e2e).group(1))]
tries = re.findall(r"\[E2E\]   grasp idx=(\d+) \(conf=([\d.]+)\) '([^']+)' -> status=(.*)", e2e)
N_FAILED_GRASPS = len({i for i, _, _, s in tries if "success=False" in s} - {i for i, _, _, s in tries if "success=False" not in s})
CH_CONF = [c for _, c, _, s in tries if "success=False" not in s][-1]

traj = json.load(open(os.path.join(RUN, "trajectory.json")))
Q = np.array([f["joint_position"] for f in traj["frames"]])


def grasp_geo(run):
    """The planned grasp of a run: approach angle below horizontal (deg), fingertip height above the table top (m) and
    as a fraction of the seen object's height. Fingertips = 0.12 m along the approach axis, as in the height filter."""
    g = np.array(json.load(open(os.path.join(run, "trajectory.json")))["annotations"]["target_grasp_transform"])
    tb = next(b for b in yaml.safe_load(open(os.path.join(run, "env.yaml")))["extra_collision"] if b["name"] == "table")
    z = np.array([float(l.split()[3]) for l in open(os.path.join(run, "object_seen.obj")) if l.startswith("v ")])
    tip = g[2, 3] + 0.12 * g[2, 2]
    return math.degrees(math.asin(-g[2, 2])), tip - (tb["pose"][2] + tb["dims"][2] / 2), (tip - z.min()) / (z.max() - z.min())


G_ELEV, G_TIP, _ = grasp_geo(RUN)
DT_ROW = 1.0 / traj["fps"] * round(float(EXE_S) / (len(Q) / traj["fps"]))       # 0.1 s per row: sent 3x slower


def fit_start(a, b, lo, hi):          # when did row a go out: best match of /joint_states to rows [a, b)
    best = min(np.arange(lo, hi, 0.05), key=lambda t0: np.abs(np.stack(
        [np.interp(t0 + DT_ROW * np.arange(b - a), JS[:, 0], JS[:, 1 + j]) for j in range(7)], 1) - Q[a:b, :7]).mean())
    return float(best)


i_move = int(np.argmax(np.abs(JS[:, 1:8] - JS[0, 1:8]).max(1) > 0.002))
T_G1 = fit_start(0, N_GOAL1, JS[i_move, 0] - 5, JS[i_move, 0] + 5)                 # goal 1: rows [0, N_GOAL1)
T_G2 = fit_start(N_GOAL1 - 1, len(Q), T_G1 + DT_ROW * N_GOAL1 - 5, T_G1 + DT_ROW * N_GOAL1 + 25)   # goal 2 from row N_GOAL1-1


def row_time(i):
    return T_G1 + DT_ROW * i if i < N_GOAL1 else T_G2 + DT_ROW * (i - (N_GOAL1 - 1))


T_ARM_END = row_time(len(Q) - 1)
END_POSE = pose_at(BACK[1] + 2)
TOTAL_S = BACK[1] - GO1[0]
ctime = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format_tags=creation_time", "-of", "csv=p=0", FRONT],
                       capture_output=True, text=True).stdout.strip()
PHONE_T0 = datetime.datetime.fromisoformat(ctime.replace("Z", "+00:00")).timestamp() + PHONE_LATE
FILM_S = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", FRONT],
                              capture_output=True, text=True).stdout)
FRAMES = np.loadtxt(os.path.join(RUN, "extract", "frames.csv"), delimiter=",", skiprows=1)
print(f"[fetch_video] drives {[(hms(a), hms(b)) for a, b in LEGS]}; arm goal 1 at {hms(T_G1)}, goal 2 at {hms(T_G2)}, "
      f"done {hms(T_ARM_END)}; film starts {hms(PHONE_T0)} + {PHONE_T0 % 1:.1f} s")


# ------------------------------------------------------------------ drawing
def text_layer(items):
    """items: (text, y, size, colour, font[, x-anchor]) -> BGR 1080p picture, black, texts centred (or at x if given)."""
    im = Image.new("RGB", (W, H), "black")
    d = ImageDraw.Draw(im)
    for it in items:
        s, y, size, col, f = it[:5]
        fnt = font(size, f)
        w = d.textlength(s, font=fnt)
        if len(it) < 6 and w > W - 60:                 # a centred line that is too long: smaller until it fits
            size = int(size * (W - 60) / w)
            fnt = font(size, f)
            w = d.textlength(s, font=fnt)
        x = (W - w) / 2 if len(it) < 6 else (it[5] if it[5] >= 0 else W + it[5] - w)
        d.text((x, y), s, font=fnt, fill=col)
    return cv2.cvtColor(np.array(im), cv2.COLOR_RGB2BGR)


def put_text(img, s, xy, size=18, col=(255, 255, 255), f=FB, bg=True):
    """Small text on a BGR picture (pane legends, node labels)."""
    fnt = font(size, f)
    w, h = int(fnt.getlength(s)) + 8, size + 8
    x, y = int(xy[0]), int(xy[1])
    x, y = max(0, min(x, img.shape[1] - w)), max(0, min(y, img.shape[0] - h))
    patch = Image.fromarray(cv2.cvtColor(img[y:y + h, x:x + w], cv2.COLOR_BGR2RGB))
    if bg:
        patch = Image.blend(patch, Image.new("RGB", patch.size, "black"), 0.6)
    ImageDraw.Draw(patch).text((4, 2), s, font=fnt, fill=col)
    img[y:y + h, x:x + w] = cv2.cvtColor(np.array(patch), cv2.COLOR_RGB2BGR)


def fit(img, w, h):
    s = min(w / img.shape[1], h / img.shape[0])
    r = cv2.resize(img, (int(round(img.shape[1] * s)), int(round(img.shape[0] * s))), interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_CUBIC)
    out = np.zeros((h, w, 3), np.uint8)
    y, x = (h - r.shape[0]) // 2, (w - r.shape[1]) // 2
    out[y:y + r.shape[0], x:x + r.shape[1]] = r
    return out


class Writer:
    def __init__(self, name):
        self.path = os.path.join(T, name + ".mp4")
        self.p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}",
                                   "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", os.environ.get("CRF", "19"),
                                   "-preset", os.environ.get("PRESET", "medium"),
                                   "-video_track_timescale", "15360", self.path], stdin=subprocess.PIPE)

    def add(self, frame, n=1):
        b = np.ascontiguousarray(frame).tobytes()
        for _ in range(n):
            self.p.stdin.write(b)

    def close(self):
        self.p.stdin.close()
        self.p.wait()


def want(name):
    return not ((ONLY and name not in ONLY) and os.path.exists(os.path.join(T, name + ".mp4")))


def card(name, sec, items, picture=None, pic_box=None):
    """A still: texts on black, optionally a picture fitted into pic_box (x, y, w, h)."""
    if not want(name):
        return
    f = text_layer(items)
    if picture is not None:
        x, y, w, h = pic_box
        f[y:y + h, x:x + w] = fit(picture, w, h)
    wr = Writer(name)
    wr.add(f, int(sec * FPS))
    wr.close()


# ------------------------------------------------------------------ the top-down Nav2 picture
def load_map():
    y = yaml.safe_load(open(MAPF))
    img = cv2.imread(os.path.join(os.path.dirname(MAPF), y["image"]), 0)[::-1]       # row 0 = lowest y
    rgb = np.empty(img.shape + (3,), np.uint8)
    rgb[:] = (150, 150, 150)
    rgb[img >= 250] = (242, 242, 242)
    rgb[img <= 5] = (25, 25, 25)
    return rgb, y["resolution"], y["origin"][0], y["origin"][1]


MAP = load_map()


class View:
    """A window of the map: x0, y0 = lower-left corner in metres, s = pixels per metre, w x h pixels."""
    def __init__(self, x0, y0, s, w, h):
        self.x0, self.y0, self.s, self.w, self.h = x0, y0, s, w, h
        self.base = self.grid(MAP[0], MAP[2], MAP[3], MAP[1], border=(150, 150, 150))

    def px(self, x, y):
        return int(round((x - self.x0) * self.s)), int(round(self.h - (y - self.y0) * self.s))

    def grid(self, g, ox, oy, res, th=0.0, tx=0.0, ty=0.0, border=0):
        """Warp a grid (row 0 = lowest y, origin ox, oy in a frame that sits at (tx, ty, th) in the map) into the window."""
        c, s_, k = math.cos(th), math.sin(th), self.s * res
        ax, ay = ox + 0.5 * res, oy + 0.5 * res
        M = np.float32([[k * c, -k * s_, self.s * (c * ax - s_ * ay + tx - self.x0)],
                        [-k * s_, -k * c, self.h - self.s * (s_ * ax + c * ay + ty - self.y0)]])
        return cv2.warpAffine(g, M, (self.w, self.h), flags=cv2.INTER_NEAREST, borderValue=border)


# The local costmap is published in odom. Its window is centred on the robot, so the centres (odom) against the recorded
# map poses give the odom -> map rotation (one rigid fit over the run); the shift is taken per costmap from the robot's
# map pose at that moment (centre = robot, to within a cell), because AMCL moves odom in the map during the run.
LCM = nav["lcm"]
_c = np.array([[r[1] + r[4].shape[1] * r[3] / 2, r[2] + r[4].shape[0] * r[3] / 2] for r in LCM])
_p = np.array([pose_at(r[0])[:2] for r in LCM])
_ok = np.array([r[0] for r in LCM]) > GO1[0] - 5            # after the start pose was set
_cm, _pm = _c[_ok].mean(0), _p[_ok].mean(0)
_U, _, _Vt = np.linalg.svd((_c[_ok] - _cm).T @ (_p[_ok] - _pm))
_R = (_U @ _Vt).T
ODOM_TH = math.atan2(_R[1, 0], _R[0, 0])
LCM_T = np.array([r[0] for r in LCM])
SCAN, PLAN = nav["scan"], nav["plan"]
SCAN_T, PLAN_T = np.array([r[0] for r in SCAN]), np.array([r[0] for r in PLAN])


def rect_px(v, x, y, yaw, box=FOOT):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([v.px(x + c * a - s * b, y + s * a + c * b) for a, b in
                     ((box[0], box[2]), (box[1], box[2]), (box[1], box[3]), (box[0], box[3]))], np.int32)


def pose_marker(f, v, p, col, thick=2, arrow=0.45):
    x, y, yaw = p
    cv2.polylines(f, [rect_px(v, x, y, yaw)], True, col, thick, cv2.LINE_AA)
    cv2.arrowedLine(f, v.px(x, y), v.px(x + arrow * math.cos(yaw), y + arrow * math.sin(yaw)), col, thick, cv2.LINE_AA, tipLength=0.3)


def nav_pane(v, t, t_from, goal, legend=True):
    """The window at robot time t: map, local costmap, plan, trail since t_from, lidar hits, goal, footprint, object."""
    f = v.base.copy()
    k = int(np.searchsorted(LCM_T, t, side="right")) - 1
    if k >= 0:
        a = LCM[k][4].astype(np.int16)
        col = np.zeros(a.shape + (3,), np.uint8)
        u = np.clip(a / 98.0, 0, 1)[..., None]
        col[:] = (np.array([255, 120, 40]) * (1 - u) + np.array([140, 40, 200]) * u).astype(np.uint8)     # blue -> purple
        col[a >= 99] = (0, 0, 230)                                                                       # lethal / inscribed
        sh = np.array(pose_at(LCM_T[k])[:2]) - _R @ _c[k]
        args = (LCM[k][1], LCM[k][2], LCM[k][3], ODOM_TH, sh[0], sh[1])
        al = v.grid((a > 0).astype(np.float32) * 0.36, *args)[..., None]
        f = (f * (1 - al) + v.grid(col, *args) * al).astype(np.uint8)
    leg = next((l for l in LEGS if l[0] - 1.5 <= t <= l[1] + 0.3), None)
    if leg is not None:
        k = int(np.searchsorted(PLAN_T, t, side="right")) - 1
        if k >= 0 and PLAN_T[k] >= leg[0] - 3 and len(PLAN[k][1]) > 1:
            cv2.polylines(f, [np.array([v.px(*p) for p in PLAN[k][1]], np.int32)], False, (0, 170, 0), 3, cv2.LINE_AA)
    tr = POSE[(POSE[:, 0] >= t_from) & (POSE[:, 0] <= t)]
    if len(tr) > 1:
        cv2.polylines(f, [np.array([v.px(x, y) for x, y in tr[:, 1:3]], np.int32)], False, (255, 80, 0), 3, cv2.LINE_AA)
    x, y, yaw = pose_at(t)
    k = int(np.searchsorted(SCAN_T, t, side="right")) - 1
    if k >= 0:
        _, a0, da, r = SCAN[k]
        sx, sy, syaw = pose_at(SCAN_T[k])
        ok = np.isfinite(r) & (r > 0.05) & (r < 20)
        ang = syaw + a0 + da * np.arange(len(r))[ok]
        for hx, hy in zip(sx + r[ok] * np.cos(ang), sy + r[ok] * np.sin(ang)):
            cv2.circle(f, v.px(hx, hy), 2, (0, 0, 255), -1)
    if goal is not None:
        pose_marker(f, v, goal, (0, 150, 0))
    cv2.drawMarker(f, v.px(*OBJ[:2]), (0, 200, 255), cv2.MARKER_STAR, 22, 3, cv2.LINE_AA)
    cv2.circle(f, v.px(*OBJ[:2]), 13, (0, 140, 255), 2, cv2.LINE_AA)
    pose_marker(f, v, (x, y, yaw), (200, 60, 0), 3)
    if legend:
        f[:34] = (f[:34] * 0.3).astype(np.uint8)
        put_text(f, "green: Nav2 plan, goal   blue: driven, robot   red dots: lidar   blue-purple-red: local costmap   star: object",
                 (8, 5), 15, bg=False)
        put_text(f, f"{hms(t)}  robot ({x:.2f}, {y:.2f}, {(math.degrees(yaw) + 180) % 360 - 180:.0f} deg)", (8, v.h - 30), 17)
    return f


# ------------------------------------------------------------------ the two-pane run pieces
def front_reader(t0, t1, speed):
    """The filmed front view between robot times t0, t1, sped up, 960x540 frames at 30 fps."""
    p = subprocess.Popen(["ffmpeg", "-loglevel", "error"] + (["-noautorotate"] if CFG.get("front_noautorotate") else []) +   # a film whose rotation tag is wrong
                         ["-ss", f"{t0 - PHONE_T0:.3f}", "-t", f"{t1 - t0:.3f}", "-i", FRONT,
                          "-vf", f"setpts=PTS/{speed},fps={FPS},scale={PW}:{PH}", "-an", "-f", "rawvideo", "-pix_fmt", "bgr24", "-"],
                         stdout=subprocess.PIPE)
    last = np.zeros((PH, PW, 3), np.uint8)
    try:
        while True:
            b = p.stdout.read(PW * PH * 3)
            if len(b) == PW * PH * 3:
                last = np.frombuffer(b, np.uint8).reshape(PH, PW, 3)
            yield last
    finally:
        p.kill()


def head_frame(t):
    k = min(int(np.searchsorted(FRAMES[:, 1], t)), len(FRAMES) - 1)
    return cv2.imread(os.path.join(RUN, "extract", "frames", f"{int(FRAMES[k, 0]):06d}.jpg"))


def run_piece(name, t0, t1, speed, right_label, right, caps, note=None):
    """caps: (t_from, t_to, line, small grey line under it), robot time. right(t) -> a picture for the right pane."""
    if not want(name):
        return
    wr, fr, layers = Writer(name), front_reader(t0, t1, speed), {}
    n = int((t1 - t0) / speed * FPS)
    for i in range(n):
        t = t0 + i / FPS * speed
        cap = next(((c[2], c[3]) for c in caps if c[0] <= t < c[1]), ("", ""))
        show_note = note if note and i < 4 * FPS else ""
        key = (cap, show_note)
        if key not in layers:
            layers[key] = text_layer([
                ("Real robot - front view", PY0 - 38, 24, "white", FB, 12),
                (right_label, PY0 - 38, 24, "white", FB, PW + 12),
                (f"x{speed}", PY0 - 96, 40, (255, 210, 60), FB, -24),
                (show_note, PY0 - 86, 24, GREY, FR, 12),
                (cap[0], PY0 + PH + 56, 34, "white", FB),
                (cap[1], PY0 + PH + 116, 27, (200, 200, 200), FR)])
        f = layers[key].copy()
        f[PY0:PY0 + PH, :PW - 3] = next(fr)[:, :PW - 3]
        f[PY0:PY0 + PH, PW + 3:] = fit(right(t), PW - 3, PH)
        wr.add(f)
    fr.close()
    wr.close()


def inset(pane, img, label, w=340):
    im = cv2.resize(img, (w, int(img.shape[0] * w / img.shape[1])), interpolation=cv2.INTER_AREA)
    y, x = pane.shape[0] - im.shape[0] - 40, pane.shape[1] - w - 8
    pane[y:y + im.shape[0], x:x + w] = im
    cv2.rectangle(pane, (x - 1, y - 1), (x + w, y + im.shape[0]), (255, 255, 255), 1)
    put_text(pane, label, (x, y - 26), 16)


# ------------------------------------------------------------------ the pieces
PARTS = []          # (name, chapter label or None)


# --- p0: the sentence
card("p0", 5, [
    (SENTENCE, 440, 54, "white", FB),
    ("Input: this one sentence + a scene graph of the room + a Nav2 map.", 560, 30, GREY, FR),
    ("ROBOTIS AI Worker FFW-SG2 (swerve base, right arm, RH-P12-RN gripper, head ZED Mini). Real robot.", 610, 28, GREY, FR),
    ("Nothing in this run is teleoperated.", 656, 28, GREY, FR)])
PARTS.append(("p0", "The sentence"))

# --- p1: the scene graph
dsg = json.load(open(DSG))
labels = dict(dsg["metadata"]["labelspaces"]["_l2p0"])
NODES = sorted([(n["attributes"]["semantic_label"], n["attributes"]["name"], n["attributes"]["position"]) for n in dsg["nodes"]
                if n.get("layer") == 2 and n.get("partition") == 0 and 21 <= n["attributes"].get("semantic_label", -1) <= 34])
if want("p1"):
    start = pose_at(GO1[0] - 1)
    v = View(min(-1.1, start[0] - 0.6), -2.6, 190, 1090, 800)  # x -1.1..4.64 (further left if the robot waits there), y -2.6..1.61
    f = v.base.copy()
    pose_marker(f, v, start, (200, 60, 0), 3)
    put_text(f, "robot (waiting place)", (v.px(start[0], start[1])[0] - 90, v.px(start[0], start[1])[1] + 70), 18)
    tgt = None
    for k, (lab, name, p) in enumerate(NODES):
        c = v.px(p[0], p[1])
        hit = name == obj_name
        if hit:
            tgt = c
            continue
        cv2.circle(f, c, 13, (90, 60, 20), -1, cv2.LINE_AA)
        cv2.circle(f, c, 13, (255, 200, 120), 2, cv2.LINE_AA)
    # numbers pushed apart by hand-free rule: label on a ring around the dot, alternating sides for close neighbours
    for k, (lab, name, p) in enumerate(NODES):
        c = v.px(p[0], p[1])
        if name == obj_name:
            cv2.circle(f, c, 17, (0, 140, 255), -1, cv2.LINE_AA)
            cv2.circle(f, c, 26, (0, 200, 255), 3, cv2.LINE_AA)
        s = str(k + 1)
        fn = font(15)
        im = Image.fromarray(cv2.cvtColor(f, cv2.COLOR_BGR2RGB))
        ImageDraw.Draw(im).text((c[0] - fn.getlength(s) / 2, c[1] - 9), s, font=fn, fill="white")
        f = cv2.cvtColor(np.array(im), cv2.COLOR_RGB2BGR)
    put_text(f, "desk", v.px(2.55, -0.2), 20, (220, 220, 220))
    items = [(f"Scene graph (Hydra DSG, made earlier): {len(NODES)} tabletop objects, each a node with a name and a map position", 36, 30, "white", FB),
             (f"The scene graph only tells the robot where to drive: '{QUERY}' is node {[n[1] for n in NODES].index(obj_name) + 1} at map "
              f"({OBJ[0]:.2f}, {OBJ[1]:.2f}), z {OBJ[2]:.2f} m", 960, 30, "white", FB),
             ("The grasp itself is found later, by the head camera. Map: Nav2 occupancy map (black = occupied, desk and rack painted in).",
              1012, 24, GREY, FR)]
    y = 150
    for k, (lab, name, p) in enumerate(NODES):
        hit = name == obj_name
        col = (255, 200, 60) if hit else (225, 225, 225)
        shown = f"{name}  =  '{QUERY}'" if hit else name
        items.append((f"{k + 1:2d}", y, 24, col, FB, 1150))
        items.append((shown, y - (2 if hit else 0), 24, col, FK if hit or not name.isascii() else FR, 1200))
        items.append((f"({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})", y, 22, col if hit else GREY, FR, -30))
        y += 52
    layer = text_layer(items)
    layer[110:910, 30:1120] = f
    wr = Writer("p1")
    wr.add(layer, 10 * FPS)
    wr.close()
PARTS.append(("p1", "Scene graph: where the object is"))

# --- p2..p4: the drive there
VD = View(-1.3, -2.85, 160, PW, PH)                             # x -1.3..4.7, y -2.85..0.525
VC = View(-0.1, -2.6, 240, PW, PH)                              # close-up for the corrections: x -0.1..3.9, y -2.6..-0.35
TOP = "Nav2 top-down view - drawn afterwards from the recorded topics"
ta, tb = max(GO1[0] - 2.5, PHONE_T0 + 0.1), GO1[1] + 2.0      # the film may start after the first wheel command
s1, s2 = pose_at(GO1[1] + 1.5), pose_at(GO2[1] + 0.5)
run_piece("p2", ta, tb, SP_DRIVE, TOP, lambda t: nav_pane(VD, t, ta, APPROACH), [
    (0, 9e18, f"1  Nav2 drives near the object: {SHORT} m short of its scene-graph position ({OBJ[0]:.2f}, {OBJ[1]:.2f})",
     f"Goal ({APPROACH[0]:.2f}, {APPROACH[1]:.2f}), path {PATH1} m. Nav2 stops at ({s1[0]:.2f}, {s1[1]:.2f}).")])
PARTS.append(("p2", "Nav2 drives near the object"))
tc = GO2[1] + 1.0
SPOT_TXT = "grasp spot" if SPOT_COMPUTED else "saved grasp spot"
D_SPOT = math.hypot(s2[0] - SPOT[0], s2[1] - SPOT[1])
run_piece("p3", tb, tc, SP_DRIVE, TOP, lambda t: nav_pane(VD, t, ta, SPOT), [
    (0, 9e18, f"2  Nav2 drives to the {SPOT_TXT} ({SPOT[0]:.2f}, {SPOT[1]:.2f}, {math.degrees(SPOT[2]):.0f} deg)" +
     (", computed from the scene-graph position" if SPOT_COMPUTED else ""),
     f"Path {PATH2} m. Nav2 stops at ({s2[0]:.2f}, {s2[1]:.2f}, {math.degrees(s2[2]):.0f} deg) - "
     f"{D_SPOT:.2f} m from the spot, so the camera {'takes over' if ALIGN else 'checks where the object is'}.")])
PARTS.append(("p3", f"Nav2 drives to the {SPOT_TXT}"))

td = SEEN[-1][0] + (3.0 if ALIGN else 9.0)              # a single look: stay long enough to read what it found
LOOKS = [cv2.imread(os.path.join(RUN, f"look{k + 1}", "capture", "obj_lang_overlay.png")) for k in range(NL)]
caps = []
for k in range(NL):
    a = LOOK_T[k] if k else tc
    caps.append((a, SEEN[k][0], (f"3  Camera-guided correction, look {k + 1} of {NL}" if ALIGN else "3  Camera check of the stand") +
                 ": one head-camera frame, C-RADIO finds the object",
                 f"Wanted: the object at ({WANT[0]}, {WANT[1]}) m (forward, left) from the base."))
    nxt = LOOK_T[k + 1] if k < NL - 1 else 9e18
    res = (f"-> turn {ALIGN[k][0]} deg, drive {ALIGN[k][1]} m" if k < NL - 1 else
           "-> close enough, no more driving" if ALIGN else "-> close enough at the first look: no correction drive")
    caps.append((SEEN[k][0], nxt, f"3  Look {k + 1}: object seen at ({SEEN[k][1]}, {SEEN[k][2]}) m, wanted ({WANT[0]}, {WANT[1]})  {res}",
                 "The base turns and drives a little; then it looks again." if k < NL - 1 else
                 "From here the arm plan starts: one more head-camera frame."))


def corr_pane(t):
    k = sum(1 for s in SEEN if s[0] <= t) - 1
    goal = None
    if 0 <= k < len(ALIGN):
        goal = (float(ALIGN[k][2]), float(ALIGN[k][3]), math.radians(float(ALIGN[k][4])))
    f = nav_pane(VC, t, tc, goal)
    if k >= 0:
        inset(f, LOOKS[k], f"look {k + 1}: C-RADIO mask")
    return f


run_piece("p4", tc, td, SP_LOOK, TOP.replace("view", "view (close-up)").replace("afterwards ", ""), corr_pane, caps)
PARTS.append(("p4", "Camera-guided correction of the stand" if ALIGN else "Camera check of the stand"))

# --- p5: what the camera saw, what the words found
CAP = os.path.join(RUN, "capture")
caminfo = json.load(open(os.path.join(CAP, "camera_info.json")))
box = (320, 110, 1280, 716)
T_EXEC = re.search(r"\[(\d\d:\d\d:\d\d)\] 6. ROS 2 execute", runlog).group(1)
cut_note = (f"cut: {hms(SEEN[-1][0] if ALIGN else td)} - {T_EXEC} "
            f"(lidar match, capture, planning) is shown as these cards, not as footage")
card("p5a", 3.5, [
    (f"4  Head camera (ZED Mini, {caminfo['width']}x{caminfo['height']}): one RGB-D frame from the corrected stand", 40, 30, "white", FB),
    ("Everything the arm does next is planned from this one frame.", 880, 28, GREY, FR)],
    cv2.imread(os.path.join(CAP, "rgb.png")), box)
card("p5b", 6, [
    (f"4  C-RADIO scores every image patch for '{QUERY}' against {AGAINST}", 40, 28, "white", FB),
    (f"FOUND on the table, p={FOUND_P}: {FOUND_PX} px, centre ({FOUND[0]}, {FOUND[1]}, {FOUND[2]}) m from the base", 880, 30, "white", FB),
    ("The mask is grown to the object's outline with the depth image." +
     (f" Regions under {MINPX.group(1)} px are ignored." if MINPX else ""), 934, 26, GREY, FR)],
    cv2.imread(os.path.join(CAP, "obj_lang_overlay.png")), box)
PARTS += [("p5a", "Head camera frame"), ("p5b", "C-RADIO finds the object from the words")]

# --- p6: GraspGenX candidates, cuRobo's path, the obstacle boxes
env = yaml.safe_load(open(os.path.join(RUN, "env.yaml")))
BOXES = env["extra_collision"]
PALM = np.array([next(p["transform"] for p in f["parts"] if p["name"] == "gripper_r_rh_p12_rn_base") for f in traj["frames"]])
TIP = PALM[:, :3, 3] + 0.12 * PALM[:, :3, 2]                   # fingertips ~0.12 m along the tool's +z
BG = "#141414"


def box_corners(b):
    d, (x, y, z, qw, qx, qy, qz) = np.array(b["dims"]) / 2, b["pose"]
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    c, s = math.cos(yaw), math.sin(yaw)
    xy = np.array([[c * a - s * bb + x, s * a + c * bb + y] for a, bb in ((-d[0], -d[1]), (d[0], -d[1]), (d[0], d[1]), (-d[0], d[1]))])
    return xy, z - d[2], z + d[2]


def box_colour(name):
    return {"table": "#ffd23c", "map_desk": "#ff8c3c", "map_rack": "#c878ff", "map_behind": "#ff5050"}.get(name, "#8c8c8c")


def style3d(ax, title):
    ax.set_facecolor(BG)
    ax.set_title(title, color="white", fontsize=15, fontweight="bold")
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.set_pane_color((0.1, 0.1, 0.1, 1))
        a.label.set_color("#bbbbbb")
        a._axinfo["grid"]["color"] = (0.3, 0.3, 0.3, 1)
    ax.tick_params(colors="#999999", labelsize=9)
    ax.set_xlabel("x forward (m)"), ax.set_ylabel("y left (m)"), ax.set_zlabel("z up (m)")


if want("p6a") or want("p6b"):
    depth = np.load(os.path.join(CAP, "depth.npy"))
    seg = cv2.imread(os.path.join(CAP, "seg.png"), -1)
    Kc = np.array(caminfo["K"])
    Tc = np.array(json.load(open(os.path.join(CAP, "meta_data.json")))["camera_pose"])
    vv, uu = np.mgrid[:depth.shape[0], :depth.shape[1]]
    pc = np.stack([(uu - Kc[0, 2]) / Kc[0, 0] * depth, (vv - Kc[1, 2]) / Kc[1, 1] * depth, depth], -1)
    pw = pc @ Tc[:3, :3].T + Tc[:3, 3]
    good = (depth > 0.2) & (depth < 3)
    objp = pw[good & (seg > 0)]
    c0 = objp.mean(0)
    near = pw[good & (seg == 0) & (np.abs(pw[..., 0] - c0[0]) < 0.3) & (np.abs(pw[..., 1] - c0[1]) < 0.3) & (np.abs(pw[..., 2] - c0[2]) < 0.2)][::3]
    gj = json.load(open(os.path.join(RUN, "grasps.json")))
    G = np.array(gj["grasps"])
    passed = np.array(traj["annotations"]["all_grasps"])
    chosen = np.array(traj["annotations"]["target_grasp_transform"])
    is_ok = [bool((np.abs(passed - g).reshape(len(passed), -1).max(1) < 1e-6).any()) for g in G]
    seg_end = np.cumsum([n for _, n in SEGS])

    fig = plt.figure(figsize=(18.6, 7.4), dpi=100, facecolor=BG)
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    style3d(ax, f"GraspGenX: {N_RET} grasps (grey {int(N_RET) - int(N_OK)} rejected, green {N_OK} kept, orange planned)")
    ax.scatter(*near.T, s=1, c="#555555")
    ax.scatter(*objp[::2].T, s=3, c="#e6d23c")

    def hand(g, col, lw, al):
        p, z = g[:3, 3], g[:3, 2]
        ax.plot(*np.stack([p, p + 0.12 * z]).T, color=col, lw=lw, alpha=al)
        ax.scatter(*p, s=10, c=col, alpha=al)
    for g, ok in zip(G, is_ok):
        hand(g, "#35d07f" if ok else "#8a8a8a", 1.6 if ok else 1.0, 0.9 if ok else 0.6)
    hand(chosen, "#ff8c1a", 4, 1)
    lim = lambda c, r: (c - r, c + r)
    ax.set_xlim(*lim(c0[0], 0.2)), ax.set_ylim(*lim(c0[1], 0.2)), ax.set_zlim(c0[2] - 0.1, c0[2] + 0.3)
    ax.view_init(22, -125)
    ax = fig.add_subplot(1, 2, 2, projection="3d")
    style3d(ax, "cuRobo: planned path of the fingertips (palm link + 0.12 m)")
    ax.scatter(*near[::2].T, s=1, c="#555555")
    ax.scatter(*objp[::2].T, s=3, c="#e6d23c")
    names = {"reach": ("#4aa3ff", 0, 2), "straight in": ("#35d07f", 2, 4), "lift": ("#ff8c1a", 6, 8), "fold to carry": ("#ff5fa2", 8, 9)}
    for lab, (col, a, b) in names.items():
        i0, i1 = (seg_end[a - 1] if a else 0), seg_end[b - 1]
        ax.plot(*TIP[i0:i1 + 1].T, color=col, lw=3, label=lab)
    ax.scatter(*TIP[0], s=40, c="white")
    ax.legend(loc="upper left", facecolor=BG, edgecolor="#555555", labelcolor="white", fontsize=12)
    ax.set_xlim(0.0, 0.9), ax.set_ylim(-0.75, 0.15), ax.set_zlim(0.4, 1.3)
    ax.view_init(20, -125)
    fig.subplots_adjust(0.0, 0.02, 1.0, 0.94, 0.0, 0.0)
    fig.savefig(os.path.join(T, "plot_grasp.png"), facecolor=BG)
    plt.close(fig)

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(18.6, 7.4), dpi=100, facecolor=BG, gridspec_kw={"width_ratios": [1.15, 1]})
    for ax, title in ((a1, "Obstacle boxes from above (base_link: x forward, y left)"), (a2, "From the side (x forward, z up)")):
        ax.set_facecolor(BG)
        ax.set_title(title, color="white", fontsize=15, fontweight="bold")
        ax.tick_params(colors="#999999")
        ax.grid(color="#333333")
        ax.set_aspect("equal")
        for s in ax.spines.values():
            s.set_color("#555555")
    order = {"map_behind": 0, "map_wall": 1, "map_rack": 2, "map_desk": 3, "table": 4}
    seen_lab = set()
    for b in sorted(BOXES, key=lambda b: order.get(re.sub(r"_\d+$", "", b["name"]), 1)):
        base = re.sub(r"_\d+$", "", b["name"])
        xy, z0, z1 = box_corners(b)
        col = box_colour(base)
        lab = {"table": "table slab (seen by the head camera)", "map_desk": "desk, floor to top (Nav2 map)", "map_rack": "rack (Nav2 map)",
               "map_wall": "wall tiles (Nav2 map)", "map_behind": "no-go box behind the base"}.get(base, base)
        a1.add_patch(plt.Polygon(xy, closed=True, fc=col + "55", ec=col, lw=2, label=None if lab in seen_lab else lab))
        seen_lab.add(lab)
        a2.add_patch(plt.Rectangle((xy[:, 0].min(), z0), np.ptp(xy[:, 0]), z1 - z0, fc=col + "33", ec=col, lw=2))
    a1.add_patch(plt.Rectangle((FOOT[0], FOOT[2]), FOOT[1] - FOOT[0], FOOT[3] - FOOT[2], fc="none", ec="#4aa3ff", lw=2.5, label="robot footprint"))
    a2.plot([FOOT[0], FOOT[1]], [0, 0], color="#4aa3ff", lw=4)
    for ax, k in ((a1, 1), (a2, 2)):
        ax.plot(TIP[:, 0], TIP[:, k], color="white", lw=2.5, label="planned fingertip path" if k == 1 else None)
        ax.scatter([float(FOUND[0])], [float(FOUND[k])], s=90, c="#e6d23c", zorder=5, label="object (C-RADIO)" if k == 1 else None)
    a1.set_xlim(-2.2, 2.9), a1.set_ylim(-2.2, 1.9)
    a2.set_xlim(-2.2, 2.9), a2.set_ylim(0, 1.95)
    a1.legend(loc="lower left", facecolor=BG, edgecolor="#555555", labelcolor="white", fontsize=11)
    fig.subplots_adjust(0.04, 0.06, 0.99, 0.93, 0.08, 0.0)
    fig.savefig(os.path.join(T, "plot_boxes.png"), facecolor=BG)
    plt.close(fig)

card("p6a", 9, [
    (f"5  GraspGenX proposes grasps for the RH-P12-RN on the seen points only: {N_GEN[1]} candidates, {N_GEN[0]} clear of the scene "
     f"(conf {CONF_LO}-{CONF_HI})", 34, 27, "white", FB),
    ((f"Height band (fingertips at {ZBAND.group(1)}-{ZBAND.group(2)}% of the object's {ZBAND.group(3)} m): {ZBAND.group(4)} of "
      f"{ZBAND.group(5)}.  " if ZBAND else "") +
     f"Gripper-mesh check: {N_OK} of {N_MESH} do not cut into the seen object; cuRobo gets only those", 84, 27, "white", FB),
    (f"6  cuRobo tries them best first: no path for the first {N_FAILED_GRASPS}, the next (conf {CH_CONF}) plans with strategy "
     f"'{STRAT} (a={A_CM}, lift={LIFT_CM})'", 950, 27, "white", FB),
    (f"= reach to {A_CM} cm before the grasp, straight in, close, lift {LIFT_CM} cm, fold to the carry pose: {len(Q)} waypoints", 1000, 25, GREY, FR)],
    cv2.imread(os.path.join(T, "plot_grasp.png")), (30, 150, 1860, 740))
card("p6b", 8, [
    (f"6  cuRobo plans around {N_BOX} obstacle boxes: the table slab the camera saw + desk, rack, wall and a no-go box from the Nav2 map",
     40, 27, "white", FB),
    (f"Check before sending: the planned arm is clear of every box; its lowest point on the way is {LOWEST} m above the floor",
     950, 27, "white", FB),
    ("The map boxes are placed with the lidar's estimate of where the robot stands.", 1000, 25, GREY, FR)],
    cv2.imread(os.path.join(T, "plot_boxes.png")), (30, 130, 1860, 740))
PARTS += [("p6a", "GraspGenX grasp candidates + cuRobo plan"), ("p6b", "Obstacle boxes from the camera and the Nav2 map")]

# --- p7: the pick, captions from the trajectory's own segments
WHAT = {
    "go_to_pre_grasp_pose": f"7  cuRobo: collision-free reach to {A_CM} cm before the grasp",
    "hold_at_pre_grasp": f"7  cuRobo: collision-free reach to {A_CM} cm before the grasp",
    "go_from_pre_grasp_to_grasp_pose": "8  Straight in along the grasp approach (GraspGenX pose)",
    "hold_at_grasp": "8  Straight in along the grasp approach (GraspGenX pose)",
    "close_fingers": "9  RH-P12-RN closes, then holds before lifting",
    "hold_after_close": "9  RH-P12-RN closes, then holds before lifting",
    "lift_object": f"10  Lifts {LIFT_CM} cm (cuRobo, collision-checked)",
    "hold_after_lift": f"10  Lifts {LIFT_CM} cm (cuRobo, collision-checked)",
    "carry": "11  Folds the arm to the carry pose, object in hand",
}
SMALL = {"8": f"Planned grasp: approach {G_ELEV:.0f} deg below horizontal, fingertips {G_TIP:.2f} m above the table top.",
         "7": f"The plan is sent to the arm at {SPEED_TXT} speed: {N_PTS} points over {EXE_S} s.",
         "9": f"Measured after closing: gripper_r_joint1 stopped at {GRIP_RAD} rad of the commanded {GRIP_CMD} -> something is in the hand.",
         "10": "Sent only after the gripper check said it is holding.",
         "11": f"Carry pose from the plan: right-arm joints ({CARRY}) rad."}
tp0, tp1 = T_G1 - 2.0, T_ARM_END + 1.5
caps, k = [], 0
for name, n in SEGS:
    text = WHAT[name]
    a, b = row_time(k), row_time(min(k + n, len(Q) - 1))
    if caps and caps[-1][2] == text:
        caps[-1][1] = b
    else:
        caps.append([a, b, text, SMALL.get(text.split("  ")[0], "")])
    k += n
caps[0][0], caps[-1][1] = 0, 9e18
PICK_CAPS = caps
run_piece("p7", tp0, tp1, SP_ARM, "Head camera (ZED Mini) - what the robot sees", head_frame, caps, note=cut_note)
PARTS.append(("p7", None))

# --- p8: back with the object
te = min(BACK[1] + 4.0, PHONE_T0 + FILM_S - 0.2)
if PRESENT:
    te = min(te, PRESENT[0] + 1.0)                             # the hold-out starts right after the drive: its own piece
dist_home = math.hypot(END_POSE[0] - HOME[0], END_POSE[1] - HOME[1])
run_piece("p8", tp1, te, SP_BACK, TOP, lambda t: nav_pane(VD, t, tp1, HOME), [
    (0, 9e18, f"12  Nav2 drives back to the waiting place ({HOME[0]:.2f}, {HOME[1]:.2f}) holding the object",
     f"Path {VIA_TXT}{PATHB} m. Nav2 stops at ({END_POSE[0]:.2f}, {END_POSE[1]:.2f}), {dist_home:.2f} m from the waiting place, object still in the hand.")])
PARTS.append(("p8", "Nav2 drives back holding the object"))

# --- p8b: holds the object out (tools/aiw_present.py: one fixed joint pose, not a cuRobo plan)
if PRESENT:
    th = min(PRESENT[0] + PRESENT[2] + 5.0, PHONE_T0 + FILM_S - 0.2)
    run_piece("p8b", te, th, 1, "Head camera (ZED Mini) - what the robot sees", head_frame, [
        (0, 9e18, "13  Holds the object out: forearm level, pointing ahead",
         f"One fixed joint pose ({PRESENT[1]}) rad sent over {PRESENT[2]} s, gripper kept closed. Not a cuRobo plan.")])
    PARTS.append(("p8b", "Holds the object out"))

# --- p9: the end card
SPOT_HOW = ("The grasp spot was computed from the scene-graph position, not taught by hand." if SPOT_COMPUTED else
            "The grasp spot was taught once by hand.")
MISS_TXT = ""
if CFG.get("earlier_miss"):
    _mr = os.path.join(os.path.dirname(RUN), CFG["earlier_miss"])
    _ml = open(os.path.join(_mr, "run.log"), errors="ignore").read()
    assert "MISSED" in _ml and ZBAND
    MISS_TXT = (f"An earlier attempt ({CFG['earlier_miss']}) took the object at {grasp_geo(_mr)[2] * 100:.0f}% of its height and came up empty "
                f"(gripper closed to {re.search(r'gripper_r_joint1 ([\d.]+) rad after closing', _ml).group(1)} of {GRIP_CMD} rad); "
                f"the {ZBAND.group(1)}-{ZBAND.group(2)}% height band was added after that.")
card("p9", 8, [
    ("Fetched from one sentence", 330, 52, "white", FB),
    ("scene graph (where)  ->  Nav2 (drive)  ->  C-RADIO (find)  ->  GraspGenX (grasp)  ->  cuRobo (motion)  ->  Nav2 (back)", 440, 30, "white", FR),
    (f"{int(TOTAL_S) // 60} min {int(TOTAL_S) % 60} s from the first wheel command to the last "
     f"({hms(GO1[0])} - {hms(BACK[1])}); the arm motion alone {EXE_S} s at {SPEED_TXT} speed", 520, 28, GREY, FR),
    (f"Limits: this is one run. {SPOT_HOW} The arm ran at {SPEED_TXT} speed.", 600, 28, GREY, FR),
    (f"Nav2 stopped {D_SPOT:.2f} m from the grasp spot and {dist_home:.2f} m from the waiting place. The run ends with the object {'held out' if PRESENT else 'in the hand'}.",
     646, 28, GREY, FR)] + ([(MISS_TXT, 692, 28, GREY, FR)] if MISS_TXT else []))
PARTS.append(("p9", "Result and limits"))

# ------------------------------------------------------------------ join, and the YouTube text
open(os.path.join(T, "concat.txt"), "w").write("".join(f"file '{os.path.join(T, n)}.mp4'\n" for n, _ in PARTS))
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", os.path.join(T, "concat.txt"),
                "-c", "copy", "-movflags", "+faststart", OUT], check=True)


def dur(p):
    return float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", p],
                                capture_output=True, text=True).stdout)


def mmss(x):
    return f"{int(x) // 60}:{int(x) % 60:02d}"


chap, k = [], 0.0
for name, label in PARTS:
    if label:
        chap.append((k, label))
    if name == "p7":
        for a, b, text, _ in PICK_CAPS:
            chap.append((k + max(0.0, (max(a, tp0) - tp0) / SP_ARM), text.split("  ", 1)[1].split(" (")[0]))
    k += dur(os.path.join(T, name + ".mp4"))
STEP3 = (f"Correct the stand -- Nav2 stops {D_SPOT:.2f} m from the spot, so the head camera takes over: C-RADIO finds the object, "
         "the base turns and drives a little, and it looks again." if ALIGN else
         f"Check the stand -- Nav2 stops {D_SPOT:.2f} m from the spot, so the head camera checks where the object is: C-RADIO "
         "finds it, and it is within tolerance at the first look, so there is no correction drive.")
ZBAND_TXT = (f"a height band (fingertips at {ZBAND.group(1)}-{ZBAND.group(2)}% of the object's {ZBAND.group(3)} m, so the hand takes "
             f"the body) keeps {ZBAND.group(4)}; " if ZBAND else "")
TXT = f"""========================================
YouTube - Title & Description
Video: {TITLE}.mp4 (1920x1080, 30 fps, ~{dur(OUT):.0f} s)
========================================


[ TITLE ]

{TITLE}


[ DESCRIPTION ]

A ROBOTIS AI Worker (FFW-SG2) is given one sentence -- "{SENTENCE}" -- plus a scene graph of the room and a Nav2 map. It looks the object up in the scene graph, drives to it, finds it with its head camera, picks it up with its right arm and RH-P12-RN gripper, and drives back holding it. Real robot, nothing in this run is teleoperated.

The pipeline, in the order it runs:
1. Where -- a scene graph (Hydra DSG) made earlier holds {len(NODES)} tabletop objects with map positions. The object is a node at map ({OBJ[0]:.2f}, {OBJ[1]:.2f}), z {OBJ[2]:.2f} m. The scene graph is used only to know where to drive.
2. Drive -- Nav2 takes the robot {SHORT} m short of that position (path {PATH1} m), then to a {SPOT_TXT} ({SPOT[0]:.2f}, {SPOT[1]:.2f}, {math.degrees(SPOT[2]):.0f} deg; path {PATH2} m).
3. {STEP3} Wanted: object at ({WANT[0]}, {WANT[1]}) m in front of the base. Seen: {"; ".join(f"({SEEN[k][1]}, {SEEN[k][2]}) -> turn {ALIGN[k][0]} deg, drive {ALIGN[k][1]} m" for k in range(NL - 1))}{"; " if ALIGN else ""}({SEEN[-1][1]}, {SEEN[-1][2]}) -> close enough.
4. See -- NVIDIA C-RADIO scores every image patch of one head-camera RGB-D frame for the words '{QUERY}' against {AGAINST}: found on the table, p={FOUND_P}, {FOUND_PX} px, centre ({FOUND[0]}, {FOUND[1]}, {FOUND[2]}) m from the base.
5. Grasp candidates -- NVIDIA GraspGenX for the RH-P12-RN on the seen points only: {N_GEN[1]} candidates, {N_GEN[0]} clear of the scene (conf {CONF_LO}-{CONF_HI}); {ZBAND_TXT}{N_OK} of those pass a gripper-mesh check against the seen object.
6. Motion -- NVIDIA cuRobo plans reach, straight-in grasp, {LIFT_CM} cm lift and the fold to a carry pose around {N_BOX} obstacle boxes: the table slab seen by the camera plus the desk, a rack, wall tiles and a no-go box behind the base taken from the Nav2 map. No path for the first {N_FAILED_GRASPS} grasps; the next one (conf {CH_CONF}) plans. Lowest point of the arm on the way: {LOWEST} m.
7. Execute -- {N_PTS} points over {EXE_S} s ({SPEED_TXT} speed). After closing, the gripper joint stops at {GRIP_RAD} rad of the commanded {GRIP_CMD}, which is how the robot knows it is holding something; only then the lift is sent.
8. Back -- Nav2 drives back to the waiting place (path {VIA_TXT}{PATHB} m) with the object in the hand{", then holds it out with one fixed joint pose (forearm level, pointing ahead; not a cuRobo plan)" if PRESENT else ""}.

Total: {int(TOTAL_S) // 60} min {int(TOTAL_S) % 60} s from the first wheel command to the last. In the video the drives are shown x{SP_DRIVE}, the camera {"correction" if ALIGN else "check"} x{SP_LOOK}, the arm x{SP_ARM}; the lidar match and planning between the last look and the arm motion are cut and shown as cards.

Limits: this is one run. {SPOT_HOW} The arm ran at {SPEED_TXT} speed. Nav2 stopped {D_SPOT:.2f} m from the grasp spot and {dist_home:.2f} m from the waiting place.{" " + MISS_TXT if MISS_TXT else ""} The right-hand pane while driving is not RViz: it is drawn afterwards from the recorded topics (map, local costmap, lidar, plan, pose).

Setup
- Robot: ROBOTIS AI Worker FFW-SG2, swerve base, right arm (7 DoF) + RH-P12-RN gripper
- Camera: head ZED Mini, {caminfo['width']}x{caminfo['height']}
- Scene graph: Hydra (Spark DSG)
- Navigation: Nav2
- Perception: NVIDIA C-RADIO
- Grasping: NVIDIA GraspGenX
- Motion: NVIDIA cuRobo

References
- Hydra: https://github.com/MIT-SPARK/Hydra
- Nav2: https://github.com/ros-navigation/navigation2
- C-RADIO: https://github.com/NVlabs/RADIO
- GraspGenX: https://github.com/NVlabs/GraspGen
- cuRobo: https://github.com/NVlabs/curobo
- AI Worker: https://github.com/ROBOTIS-GIT/ai_worker

Chapters
""" + "\n".join(f"{mmss(a)} {h}" for a, h in chap) + """

#ROS2 #robotics #manipulation #mobilemanipulation #AIWorker #ROBOTIS #NVIDIA #Nav2 #scenegraph #cuRobo #GraspGen #CRADIO #languagegrounding #grasping
"""
# YouTube refuses a description with < or > in it
YT = os.path.join(OUT_DIR, CFG.get("youtube_txt", "youtube_title_description.txt"))
open(YT, "w").write(TXT.replace("->", "\u2192").replace("<", "").replace(">", ""))
print(f"[fetch_video] {OUT} ({dur(OUT):.1f} s)")
print(f"[fetch_video] {YT}")
