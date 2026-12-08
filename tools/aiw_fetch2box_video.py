# One explained video of a finished real-robot TWO-object fetch that ends with both objects put into a box
# (tools/fetch_two.sh with BOX=1: PREFIX_1 then PREFIX_2, the box step tools/put_in_box.sh in PREFIX_2/box). A copy of
# tools/aiw_fetch2_video.py (left as it is for the 12/07 run) with two additions:
#   - an object may need more than one stand (12/08 fetch_plan.sh: no arm path -> Nav2 to another stand, looks s2_look*):
#     the first stand's drive and correction, one card with what the plan tries ended with, the short drive, then the
#     usual cards and the pick at the last stand;
#   - the end is the drive to the stand in front of the box, the look at the box, and per arm a card, a plot of the box
#     as cuRobo got it, and the arm motion (over the box, open, fold back).
# Everything is read from files on this PC (no ROS, nothing is sent anywhere). Every number on screen comes from the
# run's logs / data; the hand-set values are the speed-up factors below and PREFIX_video.json:
#   {"sentence": "...", "phone_late": 0.4, "phone_late_how": "...", "front_noautorotate": false, "youtube_txt": "..."}
#
#   python3 tools/aiw_fetch2box_video.py PREFIX FRONT_VIDEO OUT_DIR TITLE
# PREFIX_1, PREFIX_2: fetch.log, run.log, e2e.log, look*/, s2_look*/, capture/, grasps.json, trajectory.json, env.yaml,
#   extract/ (tools/aiw_bag_extract.py); PREFIX_2/box/{look*,l,r}; PREFIX_console.out (the refused plans' reasons).
# GG: the graspgenx python (yourdfpy) for the fingertip path of the box motions.
# writes OUT_DIR/TITLE.mp4 and OUT_DIR/<youtube_txt>; the pieces stay in PREFIX_video_tmp/. PIECES=a7,e3 re-renders those.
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

PRE, FRONT, OUT_DIR, TITLE = os.path.abspath(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4]
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
T = PRE + "_video_tmp"
os.makedirs(T, exist_ok=True)
OUT = os.path.join(OUT_DIR, TITLE + ".mp4")
ONLY = [p for p in os.environ.get("PIECES", "").split(",") if p]
CFG = json.load(open(PRE + "_video.json"))
SENTENCE, PHONE_LATE = CFG["sentence"], CFG["phone_late"]
CONSOLE = open(PRE + "_console.out", errors="ignore").read()
SP_DRIVE, SP_LOOK, SP_ARM, SP_BACK, SP_HOLD = 2, 3, 3, 2, 2
GG = os.environ.get("GG", "/home/sehoon/miniconda3/envs/graspgenx/bin/python")      # speed-up factors, printed on screen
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


def hms(t):
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S")


# ------------------------------------------------------------------ the recorded topics of both runs, one timeline
NAVS = [np.load(os.path.join(f"{PRE}_{k}", "extract", "nav.npz"), allow_pickle=True) for k in (1, 2)]
POSE = np.concatenate([n["pose"] for n in NAVS])
POSE[:, 3] = np.unwrap(POSE[:, 3])
VEL = np.concatenate([n["vel"] for n in NAVS])
LCM = [r for n in NAVS for r in n["lcm"]]
SCAN = [r for n in NAVS for r in n["scan"]]
PLAN = [r for n in NAVS for r in n["plan"]]
FRAMES = []                                           # (t, path) of the head camera
for k in (1, 2):
    ex = os.path.join(f"{PRE}_{k}", "extract")
    for row in np.loadtxt(os.path.join(ex, "frames.csv"), delimiter=",", ndmin=2):
        FRAMES.append((float(row[1]), os.path.join(ex, "frames", f"{int(row[0]):06d}.jpg")))
FRAME_T = np.array([f[0] for f in FRAMES])
DAY = datetime.datetime.fromtimestamp(POSE[0, 0]).replace(hour=0, minute=0, second=0, microsecond=0)


def clock(s):                         # "14:21:25" on the PC -> epoch seconds (PC and robot clocks agree within ~1 s here)
    h, m, sec = [int(v) for v in s.split(":")]
    return (DAY + datetime.timedelta(hours=h, minutes=m, seconds=sec)).timestamp()


def pose_at(t):
    return [float(np.interp(t, POSE[:, 0], POSE[:, k])) for k in (1, 2, 3)]


mv = VEL[(np.abs(VEL[:, 1]) + np.abs(VEL[:, 2])) > 1e-3, 0]
cut = np.where(np.diff(mv) > 1.5)[0]
BURSTS = list(zip([mv[0]] + list(mv[cut + 1]), list(mv[cut]) + [mv[-1]]))


def drive(a, b):                      # every burst of wheel commands that starts inside [a, b)
    bs = [x for x in BURSTS if a <= x[0] < b]
    return (bs[0][0], bs[-1][1]) if bs else None


# ------------------------------------------------------------------ what each run says about itself
class Run:
    def __init__(s, k):
        s.dir = f"{PRE}_{k}"
        rd = lambda n: open(os.path.join(s.dir, n), errors="ignore").read()
        s.fetch, s.runlog, s.e2e = rd("fetch.log"), rd("run.log"), rd("e2e.log")
        s.arm = re.search(r"a stand for the (right|left) arm", s.fetch).group(1)
        s.side = s.arm[0]
        s.name, ox, oy, oz = re.search(r"object (.+?) at map \(([-\d.]+), ([-\d.]+)\), z ([-\d.]+)", s.fetch).groups()
        s.obj = (float(ox), float(oy), float(oz))
        s.want = re.search(r"\(wanted ([-\d.]+), ([-\d.]+)\)", s.fetch).groups()
        # one section of fetch.log per stand ("[2] ..."), one section of run.log per plan step ("1. ROS 2 capture")
        secs = re.split(r"(?=\[\d\d:\d\d:\d\d\] \[2\] )", s.fetch)[1:]
        secs[-1] = re.split(r"\[\d\d:\d\d:\d\d\] (?:\[back\]|holding it)", secs[-1])[0]
        plans = re.split(r"(?=\[\d\d:\d\d:\d\d\] 1\. ROS 2 capture)", s.runlog)[1:]
        assert len(secs) == len(plans), (len(secs), len(plans))
        s.stands = []
        for j, (sec, pl) in enumerate(zip(secs, plans)):
            d = type("Stand", (), {})()
            d.j, d.lk = j, "" if j == 0 else f"s{j + 1}_"
            d.n_clear = re.search(r"(\d+) of 36 directions", sec).group(1)
            m = re.search(r"STAND ([-\d.]+) ([-\d.]+) ([-\d.]+) path ([\d.]+)", sec)
            d.stand, d.path = (float(m.group(1)), float(m.group(2)), math.radians(float(m.group(3)))), m.group(4)
            d.t_stand = clock(re.match(r"\[(\d\d:\d\d:\d\d)\]", sec).group(1))
            d.look_t = [clock(v) for v in re.findall(r"\[(\d\d:\d\d:\d\d)\] \[2b\] look \d", sec)]
            d.expect = re.findall(r"expected at ([-\d.]+),([-\d.]+)", sec)
            d.seen = [(clock(a), b, c) for a, b, c in re.findall(r"\[(\d\d:\d\d:\d\d)\]     seen at ([-\d.]+), ([-\d.]+)", sec)]
            d.align = re.findall(r"-> turn ([-\d.]+) deg, drive ([-\d.]+) m\n(?:object is closer than wanted[^\n]*\n)?robot \(.*?\) -> \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)", sec)
            d.nl = len(d.seen)
            assert len(d.look_t) == d.nl == len(d.align) + 1 == len(d.expect), (len(d.look_t), d.nl, len(d.align), len(d.expect))
            d.lidar = re.findall(r"lidar match: \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\) score ([\d.]+)", sec)[-1]
            d.t_exit = clock(re.search(r"\[(\d\d:\d\d:\d\d)\]     pipeline exit", sec).group(1))
            d.runlog = pl
            tr = re.split(r"\[\d\d:\d\d:\d\d\] 5\. GraspGenX \+ cuRobo \(try (\d+), seed (\d+)\)", pl)
            d.tries = [(int(tr[i]), int(tr[i + 1]), tr[i + 2]) for i in range(1, len(tr), 3)]
            s.stands.append(d)
        fin = s.stands[-1]
        for a_ in ("n_clear", "stand", "path", "t_stand", "look_t", "expect", "seen", "align", "nl", "lidar"):
            setattr(s, a_, getattr(fin, a_))
        s.runlog = fin.runlog                                 # the plan step that was sent
        s.speed = re.search(r"speed (\d/\d)", s.fetch).group(1)
        # the first look's regions: where C-RADIO saw the words, and which one was taken
        l1 = rd(os.path.join("look1", "run.log"))         # (the first stand's first look)
        s.regions = re.findall(r"region\s+(\d+) px at \[\s*([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\] p=([\d.]+)", l1)
        s.near = re.search(r"--near \(([-\d.]+), ([-\d.]+)\): taking the region ([\d.]+) m from it, not the strongest match", l1)
        # the pick: the try that was sent is the last one in run.log; e2e.log holds only that try
        tries = re.split(r"\[\d\d:\d\d:\d\d\] 5\. GraspGenX \+ cuRobo \(try (\d+), seed (\d+)\)", s.runlog)
        s.pre = tries[0]
        s.tries = [(int(tries[i]), int(tries[i + 1]), tries[i + 2]) for i in range(1, len(tries), 3)]
        last = s.tries[-1][2]
        s.query, ag = re.search(r"\[text\] '([^']+)' wins \d+ px against \[(.*?)\]", s.pre).groups()
        s.against = "/".join(re.findall(r"'([^']+)'", ag))
        m = re.search(r"^FOUND obj_lang (\d+) ([-\d.]+) ([-\d.]+) ([-\d.]+)", s.pre, re.M)
        s.found_px, s.found = m.group(1), m.groups()[1:]
        grown = re.search(r"--pad-px \d+: \+\d+ px on (\d+) px", s.pre).group(1)
        s.found_p = re.search(rf"p=([\d.]+), on 'table' \(gap [-+\d.]+ m, {grown} px grown\)", s.pre).group(1)
        both = last + s.e2e                                   # a filter line the run.log grep missed is still in e2e.log
        g = lambda pat: re.search(pat, both)
        s.f_coll = g(r"Collision filter: (\d+)/(\d+) grasps clear of the scene").groups()
        s.f_horiz = g(r"Horizontal filter \(\|elevation\| <= (\d+) deg\): (\d+)/(\d+) grasps")
        s.f_vert = g(r"Vertical filter \(at least (\d+) deg down\): (\d+)/(\d+) grasps")
        s.f_side = g(r"Arm-side filter \((\w+) arm: from its own side or the front; (\d+) from above kept\): (\d+)/(\d+) grasps")
        s.f_ret = g(r"GraspGen returned (\d+) grasps; conf range \[([\d.]+), ([\d.]+)\]").groups()
        s.f_z = g(r"Height filter \(fingertips at (\d+)-(\d+)% of the object's ([\d.]+) m\): (\d+)/(\d+) grasps")
        s.f_sq = g(r"Square filter \(approach and fingers within (\d+) deg of level, object centred within (\d+) mm\): (\d+)/(\d+) grasps")
        s.f_mesh = g(r"Gripper-mesh check: (\d+) of (\d+) grasps").groups()
        s.strat, s.a_cm, s.lift_cm = g(r"plan_grasp succeeded with strategy: (\w+) \(a=(\d+), lift=(\d+)\)").groups()
        s.attach = g(r"attached what hangs below the fingertips \(([\d.]+) m at the grasp, table top ([\d.]+) m\): (\d+) spheres of ([\d.]+) m")
        s.carry_on = "carry planned with the held object attached, tool link collision on" in both
        s.carry = g(r"segment carry: \d+ waypoints \(to \[(.*?)\]\)").group(1)
        s.chk_obj = g(r"wrist and hand stay at least ([\d.]+) m from the object \(needed ([\d.]+)\)").groups()
        s.chk_held = g(r"what the hand holds stays at least ([\d.]+) m above the top \(needed ([\d.]+)\)").groups()
        s.n_box, _, s.lowest = g(r"\[check\] (\d+) obstacle boxes \((.*?)\); lowest point of the arm on the way ([\d.]+) m").groups()
        assert "[check] clear of every box" in last
        s.n_pts, s.exe_s = g(r"\[aiw_ros_execute\] (\d+) points, ([\d.]+) s").groups()
        s.n_goal1 = int(g(r"approach \+ close \+ hold: (\d+) points").group(1))
        s.grip_rad, s.grip_cmd = g(rf"gripper_{s.side}_joint1 ([\d.]+) rad after closing to ([\d.]+)").groups()
        s.t_exec = g(r"\[(\d\d:\d\d:\d\d)\] 6. ROS 2 execute").group(1)
        s.segs = [(n, int(v)) for n, v in re.findall(r"(\w+)=(\d+)", re.search(r"Segments: (.*)", s.e2e).group(1))]
        s.conf = [c for _, c, _, st in re.findall(r"grasp idx=(\d+) \(conf=([\d.]+)\) '([^']+)' -> status=(.*)", s.e2e) if "success=False" not in st][-1]
        # what the earlier tries of THIS run ended with
        s.try_txt = []
        for n, seed, txt in s.tries[:-1]:
            if "carry plan failed" in txt:
                s.try_txt.append(f"try {n}: a grasp planned, but no fold-to-carry path with the held object attached -> nothing sent")
            elif "All plan_grasp strategies failed" in txt:
                left = re.search(r"Gripper-mesh check: (\d+) of", txt)
                s.try_txt.append(f"try {n}: no path for its {left.group(1) if left else ''} candidates".replace("  ", " "))
            elif "the check refused this plan" in txt:
                s.try_txt.append(f"try {n}: a plan, refused by the check before sending")
            else:
                s.try_txt.append(f"try {n}: no trajectory")
        s.traj = json.load(open(os.path.join(s.dir, "trajectory.json")))
        s.q = np.array([f["joint_position"] for f in s.traj["frames"]])
        s.dt_row = 1.0 / s.traj["fps"] * round(float(s.exe_s) / (len(s.q) / s.traj["fps"]))
        s.js = NAVS[k - 1]["js" if s.side == "r" else "jsl"]
        i_move = int(np.argmax(np.abs(s.js[:, 1:8] - s.js[0, 1:8]).max(1) > 0.002))
        s.t_g1 = s.fit_start(0, s.n_goal1, s.js[i_move, 0] - 5, s.js[i_move, 0] + 5)
        s.t_g2 = s.fit_start(s.n_goal1 - 1, len(s.q), s.t_g1 + s.dt_row * s.n_goal1 - 5, s.t_g1 + s.dt_row * s.n_goal1 + 25)
        s.t_arm_end = s.row_time(len(s.q) - 1)
        g_ = np.array(s.traj["annotations"]["target_grasp_transform"])
        tb = next(b for b in yaml.safe_load(open(os.path.join(s.dir, "env.yaml")))["extra_collision"] if b["name"] == "table")
        s.g_elev = math.degrees(math.asin(-g_[2, 2]))
        s.g_tip = g_[2, 3] + 0.12 * g_[2, 2] - (tb["pose"][2] + tb["dims"][2] / 2)

    def fit_start(s, a, b, lo, hi):   # when did row a go out: best match of /joint_states to rows [a, b)
        return float(min(np.arange(lo, hi, 0.05), key=lambda t0: np.abs(np.stack(
            [np.interp(t0 + s.dt_row * np.arange(b - a), s.js[:, 0], s.js[:, 1 + j]) for j in range(7)], 1) - s.q[a:b, :7]).mean()))

    def row_time(s, i):
        return s.t_g1 + s.dt_row * i if i < s.n_goal1 else s.t_g2 + s.dt_row * (i - (s.n_goal1 - 1))


A, B = Run(1), Run(2)
T_BACK = clock(re.search(r"\[(\d\d:\d\d:\d\d)\] \[back\] Nav2", B.fetch).group(1))
m = re.search(r"\[back\] Nav2 to the waiting place[\s\S]*?-> pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\), path ([\d.]+) m", B.fetch)
HOME, PATHB = (float(m.group(1)), float(m.group(2)), math.radians(float(m.group(3)))), m.group(4)
for R_ in (A, B):
    for d in R_.stands:
        d.go = drive(d.t_stand, d.look_t[0])
        d.corr = [drive(d.seen[k][0], d.look_t[k + 1]) for k in range(d.nl - 1)]
    R_.go = R_.stands[0].go

# ---- the box step (tools/put_in_box.sh; its lines are in the second run's fetch.log)
BX = B.fetch.split("[5] put into the box")[1]
BOXDIR = os.path.join(B.dir, "box")
BOX_LOOK_T = [clock(v) for v in re.findall(r"\[(\d\d:\d\d:\d\d)\] \[box 1\] look \d", BX)]
BOX_SEEN = [(clock(a), b, c) for a, b, c in re.findall(r"\[(\d\d:\d\d:\d\d)\]     near wall seen at ([-\d.]+), ([-\d.]+)", BX)]
BOX_WANT = re.search(r"\(wanted ([-\d.]+), ([-\d.]+)\)", BX).groups()
BOX_ALIGN = re.findall(r"-> turn ([-\d.]+) deg, drive ([-\d.]+) m\n(?:object is closer than wanted[^\n]*\n)?robot \(.*?\) -> \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)", BX)
assert len(BOX_LOOK_T) == len(BOX_SEEN) == len(BOX_ALIGN) + 1
BOX_LIDAR = re.search(r"lidar match: \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\) score ([\d.]+)", BX).groups()
_fl = open(os.path.join(BOXDIR, "look1", "find.log"), errors="ignore").read()
BOX_QUERY, _ag = re.search(r"\[text\] '([^']+)' wins \d+ px against \[(.*?)\]", _fl).groups()


class Put:
    """One arm's part of the box step: what the plan log says, the rows that were sent, and when they went out."""
    def __init__(s, sec):
        g = lambda pat: re.search(pat, sec)
        s.arm = g(r"\[box 3\] (left|right) arm").group(1)
        s.side = s.arm[0]
        s.R = A if A.side == s.side else B
        s.dir = os.path.join(BOXDIR, s.side)
        s.t_plan = clock(re.match(r"\[(\d\d:\d\d:\d\d)\]", sec).group(1))
        s.bx0, s.bx1, s.by0, s.by1, s.ztab, s.rim = g(r"box seen: x ([-\d.]+)\.\.([-\d.]+), y ([-\d.]+)\.\.([-\d.]+), stands at z ([-\d.]+), rim ([-\d.]+)").groups()
        s.n_box = g(r"; (\d+) obstacle boxes").group(1)
        s.hang, s.n_sph, s.rad = g(r"hangs ([\d.]+) m below the fingertips \(from [^)]*\), (\d+) spheres of ([\d.]+) m attached").groups()
        s.hand, s.behind, s.clear, s.drop = g(r"planned: hand (.*?); object ([\d.]+) m behind the near wall, its lowest point ([\d.]+) m over the rim \(([\d.]+) m over the box floor\)").groups()
        s.chk_rim = g(r"over the box walls the held object's lowest point is ([-\d.]+) m above the rim").group(1)
        s.rel = g(r"at the release it is over \(([-\d.]+), ([-\d.]+)\)").groups()
        s.lowest = g(r"lowest point of the arm on the way ([\d.]+) m").group(1)
        assert "[check] clear of every box" in sec and "all rows: " in sec and "error_code 0" in sec
        s.speed = g(r"\[box 4\][^\n]*\(speed (\d/\d)\)").group(1)
        s.t_send = clock(g(r"\[(\d\d:\d\d:\d\d)\] \[box 4\]").group(1))
        s.n_pts, s.exe_s = g(r"\[aiw_ros_execute\] (\d+) points, ([\d.]+) s").groups()
        s.t_done = clock(g(r"\[(\d\d:\d\d:\d\d)\]     (?:left|right) arm: in the box").group(1))
        tr = json.load(open(os.path.join(s.dir, "trajectory.json")))
        s.q = np.array([f["joint_position"] for f in tr["frames"]])
        s.segs = [(n, int(k)) for n, k in tr["segments"]]
        s.dt_row = float(s.exe_s) / len(s.q)
        js = NAVS[1]["js" if s.side == "r" else "jsl"]
        n = s.segs[0][1]
        s.t0 = float(min(np.arange(s.t_send - 3, s.t_send + 12, 0.05), key=lambda t0: np.abs(np.stack(
            [np.interp(t0 + s.dt_row * np.arange(n), js[:, 0], js[:, 1 + j]) for j in range(7)], 1) - s.q[:n, :7]).mean()))
        s.t_end = s.t0 + s.dt_row * (len(s.q) - 1)
        s.boxes = yaml.safe_load(open(os.path.join(s.dir, "env.yaml")))["extra_collision"]

    def row_t(s, i):
        return s.t0 + s.dt_row * i


PUTS = [Put(x) for x in re.split(r"(?=\[\d\d:\d\d:\d\d\] \[box 3\] )", BX)[1:]]
BACK = drive(T_BACK, BOX_LOOK_T[0])
BOX_CORR = [drive(BOX_SEEN[k][0], BOX_LOOK_T[k + 1]) for k in range(len(BOX_SEEN) - 1)]
LEGS = [x for R_ in (A, B) for d in R_.stands for x in [d.go] + d.corr if x] + [x for x in [BACK] + BOX_CORR if x]
ctime = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format_tags=creation_time", "-of", "csv=p=0", FRONT],
                       capture_output=True, text=True).stdout.strip()
PHONE_T0 = datetime.datetime.fromisoformat(ctime.replace("Z", "+00:00")).timestamp() + PHONE_LATE
FILM_S = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", FRONT],
                              capture_output=True, text=True).stdout)
FILM_END = PHONE_T0 + FILM_S - 0.2
T_END = PUTS[-1].t_end
TOTAL_S = T_END - A.go[0]
print(f"[fetch2box_video] drives {[(hms(a), hms(b)) for a, b in LEGS]}; picks {A.arm} {hms(A.t_g1)}-{hms(A.t_arm_end)}, "
      f"{B.arm} {hms(B.t_g1)}-{hms(B.t_arm_end)}; box {[(p.arm, hms(p.t0), hms(p.t_end)) for p in PUTS]}; "
      f"film {hms(PHONE_T0)} + {PHONE_T0 % 1:.1f} s .. {hms(FILM_END)}; head camera frames {hms(FRAME_T[0])} .. {hms(FRAME_T[-1])}")
if os.environ.get("TIMES_ONLY"):
    sys.exit(0)


# ------------------------------------------------------------------ drawing (as in tools/aiw_fetch_video.py)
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


PARTS = []          # (name, chapter label or None)


def card(name, sec, items, picture=None, pic_box=None, chapter=None):
    """A still: texts on black, optionally a picture fitted into pic_box (x, y, w, h)."""
    PARTS.append((name, chapter))
    if not want(name):
        return
    f = text_layer(items)
    if picture is not None:
        x, y, w, h = pic_box
        f[y:y + h, x:x + w] = fit(picture, w, h)
    wr = Writer(name)
    wr.add(f, int(sec * FPS))
    wr.close()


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
        c, s_, k = math.cos(th), math.sin(th), self.s * res
        ax, ay = ox + 0.5 * res, oy + 0.5 * res
        M = np.float32([[k * c, -k * s_, self.s * (c * ax - s_ * ay + tx - self.x0)],
                        [-k * s_, -k * c, self.h - self.s * (s_ * ax + c * ay + ty - self.y0)]])
        return cv2.warpAffine(g, M, (self.w, self.h), flags=cv2.INTER_NEAREST, borderValue=border)


# The local costmap is published in odom; see tools/aiw_fetch_video.py for the fit (one rotation over the run, the shift
# per costmap from the robot's map pose at that moment).
_c = np.array([[r[1] + r[4].shape[1] * r[3] / 2, r[2] + r[4].shape[0] * r[3] / 2] for r in LCM])
_p = np.array([pose_at(r[0])[:2] for r in LCM])
_ok = np.array([r[0] for r in LCM]) > A.go[0] - 5            # after the start pose was set
_cm, _pm = _c[_ok].mean(0), _p[_ok].mean(0)
_U, _, _Vt = np.linalg.svd((_c[_ok] - _cm).T @ (_p[_ok] - _pm))
_R = (_U @ _Vt).T
ODOM_TH = math.atan2(_R[1, 0], _R[0, 0])
LCM_T = np.array([r[0] for r in LCM])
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
    """The window at robot time t: map, local costmap, plan, trail since t_from, lidar hits, goal, footprint, the objects."""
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
    for R_ in (A, B):
        cv2.drawMarker(f, v.px(*R_.obj[:2]), (0, 200, 255), cv2.MARKER_STAR, 22, 3, cv2.LINE_AA)
        cv2.circle(f, v.px(*R_.obj[:2]), 13, (0, 140, 255), 2, cv2.LINE_AA)
    pose_marker(f, v, (x, y, yaw), (200, 60, 0), 3)
    if legend:
        f[:34] = (f[:34] * 0.3).astype(np.uint8)
        put_text(f, "green: Nav2 plan, goal   blue: driven, robot   red dots: lidar   blue-purple-red: local costmap   stars: the objects",
                 (8, 5), 15, bg=False)
        put_text(f, f"{hms(t)}  robot ({x:.2f}, {y:.2f}, {(math.degrees(yaw) + 180) % 360 - 180:.0f} deg)", (8, v.h - 30), 17)
    return f


def front_reader(t0, t1, speed, w=PW, h=PH):
    """The filmed front view between robot times t0, t1, sped up, w x h frames at 30 fps."""
    p = subprocess.Popen(["ffmpeg", "-loglevel", "error"] + (["-noautorotate"] if CFG.get("front_noautorotate") else []) +
                         ["-ss", f"{t0 - PHONE_T0:.3f}", "-t", f"{t1 - t0:.3f}", "-i", FRONT,
                          "-vf", f"setpts=PTS/{speed},fps={FPS},scale={w}:{h}", "-an", "-f", "rawvideo", "-pix_fmt", "bgr24", "-"],
                         stdout=subprocess.PIPE)
    last = np.zeros((h, w, 3), np.uint8)
    try:
        while True:
            b = p.stdout.read(w * h * 3)
            if len(b) == w * h * 3:
                last = np.frombuffer(b, np.uint8).reshape(h, w, 3)
            yield last
    finally:
        p.kill()


def head_frame(t):
    return cv2.imread(FRAMES[min(int(np.searchsorted(FRAME_T, t)), len(FRAMES) - 1)][1])


def run_piece(name, t0, t1, speed, right_label, right, caps, note=None, chapter=None):
    """caps: (t_from, t_to, line, small grey line under it), robot time. right(t) -> a picture for the right pane."""
    PARTS.append((name, chapter))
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
        if t > FILM_END:                                # the film was stopped before the motion ended: say so on the frozen frame
            put_text(f, f"the front film ends here ({hms(FILM_END)}); the head camera goes on", (12, PY0 + PH - 40), 22)
        f[PY0:PY0 + PH, PW + 3:] = fit(right(t), PW - 3, PH)
        wr.add(f)
    fr.close()
    wr.close()


def solo_piece(name, t0, t1, speed, caps, chapter=None):
    """The front view alone, large (the head camera's recording ends before the second hold-out)."""
    PARTS.append((name, chapter))
    if not want(name):
        return
    sw, sh, sy = 1344, 756, 120
    wr, fr, layers = Writer(name), front_reader(t0, t1, speed, sw, sh), {}
    for i in range(int((t1 - t0) / speed * FPS)):
        t = t0 + i / FPS * speed
        cap = next(((c[2], c[3]) for c in caps if c[0] <= t < c[1]), ("", ""))
        if cap not in layers:
            layers[cap] = text_layer([("Real robot - front view", sy - 38, 24, "white", FB, (W - sw) // 2 + 4),
                                      (f"x{speed}", sy - 60, 40, (255, 210, 60), FB, -(W - sw) // 2 - 4),
                                      (cap[0], sy + sh + 40, 34, "white", FB), (cap[1], sy + sh + 98, 27, (200, 200, 200), FR)])
        f = layers[cap].copy()
        f[sy:sy + sh, (W - sw) // 2:(W - sw) // 2 + sw] = next(fr)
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
card("p0", 6, [
    (SENTENCE, 430, 50, "white", FB),
    ("Input: this one sentence + a scene graph of the room + a Nav2 map.", 560, 30, GREY, FR),
    ("ROBOTIS AI Worker FFW-SG2 (swerve base, two arms with RH-P12-RN grippers, head ZED Mini). Real robot.", 610, 28, GREY, FR),
    (f"One object in each hand: '{A.query}' with the {A.arm} arm, '{B.query}' with the {B.arm} arm; then both go into a {BOX_QUERY}.",
     656, 28, GREY, FR),
    ("Nothing in this run is teleoperated.", 702, 28, GREY, FR)], chapter="The sentence")

# --- p1: the scene graph, both objects
dsg = json.load(open(DSG))
NODES = sorted([(n["attributes"]["semantic_label"], n["attributes"]["name"], n["attributes"]["position"]) for n in dsg["nodes"]
                if n.get("layer") == 2 and n.get("partition") == 0 and 21 <= n["attributes"].get("semantic_label", -1) <= 34])
PARTS.append(("p1", "Scene graph: where the two objects are"))
if want("p1"):
    start = pose_at(A.go[0] - 1)
    v = View(min(-1.1, start[0] - 0.9), min(-2.6, start[1] - 0.75), 190, 1090, 800)
    f = v.base.copy()
    pose_marker(f, v, start, (200, 60, 0), 3)
    put_text(f, "robot (start, facing the box)", (v.px(start[0], start[1])[0] - 110, v.px(start[0], start[1])[1] + 70), 18)
    hit = {A.name: A, B.name: B}
    for lab, name, p in NODES:
        c = v.px(p[0], p[1])
        if name in hit:
            cv2.circle(f, c, 17, (0, 140, 255), -1, cv2.LINE_AA)
            cv2.circle(f, c, 26, (0, 200, 255), 3, cv2.LINE_AA)
        else:
            cv2.circle(f, c, 13, (90, 60, 20), -1, cv2.LINE_AA)
            cv2.circle(f, c, 13, (255, 200, 120), 2, cv2.LINE_AA)
    im = Image.fromarray(cv2.cvtColor(f, cv2.COLOR_BGR2RGB))
    fn = font(15)
    for k, (lab, name, p) in enumerate(NODES):
        c = v.px(p[0], p[1])
        ImageDraw.Draw(im).text((c[0] - fn.getlength(str(k + 1)) / 2, c[1] - 9), str(k + 1), font=fn, fill="white")
    f = cv2.cvtColor(np.array(im), cv2.COLOR_RGB2BGR)
    put_text(f, "desk", v.px(2.55, -0.2), 20, (220, 220, 220))
    idx = lambda R_: [n[1] for n in NODES].index(R_.name) + 1
    items = [(f"Scene graph (Hydra DSG, made earlier): {len(NODES)} tabletop objects, each a node with a name and a map position", 36, 30, "white", FB),
             (f"The scene graph says where to drive and where to look: node {idx(A)} at ({A.obj[0]:.2f}, {A.obj[1]:.2f}) and "
              f"node {idx(B)} at ({B.obj[0]:.2f}, {B.obj[1]:.2f})", 960, 30, "white", FB),
             ("The grasps themselves are found later, by the head camera. Map: Nav2 occupancy map (black = occupied, desk and rack painted in).",
              1012, 24, GREY, FR)]
    y = 150
    for k, (lab, name, p) in enumerate(NODES):
        h_ = name in hit
        col = (255, 200, 60) if h_ else (225, 225, 225)
        shown = f"{name}  =  '{hit[name].query}'" if h_ else name
        items.append((f"{k + 1:2d}", y, 24, col, FB, 1150))
        items.append((shown, y - (2 if h_ else 0), 24, col, FK if h_ or not name.isascii() else FR, 1200))
        items.append((f"({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})", y, 22, col if h_ else GREY, FR, -30))
        y += 52
    layer = text_layer(items)
    layer[110:910, 30:1120] = f
    wr = Writer("p1")
    wr.add(layer, 10 * FPS)
    wr.close()

VD = View(-1.3, -2.85, 160, PW, PH)                             # x -1.3..4.7, y -2.85..0.525
VC = View(-0.1, -2.6, 240, PW, PH)                              # close-up for the corrections: x -0.1..3.9, y -2.6..-0.35
TOP = "Nav2 top-down view - drawn afterwards from the recorded topics"
HEAD = "Head camera (ZED Mini) - what the robot sees"
BG = "#141414"
STEP = [0]


def step():
    STEP[0] += 1
    return STEP[0]


def box_corners(b):
    d, (x, y, z, qw, qx, qy, qz) = np.array(b["dims"]) / 2, b["pose"]
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    c, s = math.cos(yaw), math.sin(yaw)
    xy = np.array([[c * a - s * bb + x, s * a + c * bb + y] for a, bb in ((-d[0], -d[1]), (d[0], -d[1]), (d[0], d[1]), (-d[0], d[1]))])
    return xy, z - d[2], z + d[2]


def style3d(ax, title):
    ax.set_facecolor(BG)
    ax.set_title(title, color="white", fontsize=15, fontweight="bold")
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.set_pane_color((0.1, 0.1, 0.1, 1))
        a.label.set_color("#bbbbbb")
        a._axinfo["grid"]["color"] = (0.3, 0.3, 0.3, 1)
    ax.tick_params(colors="#999999", labelsize=9)
    ax.set_xlabel("x forward (m)"), ax.set_ylabel("y left (m)"), ax.set_zlabel("z up (m)")


def plots(R_, tag):
    """The grasp-candidate / fingertip-path picture and the obstacle-box picture of one pick."""
    cap = os.path.join(R_.dir, "capture")
    caminfo = json.load(open(os.path.join(cap, "camera_info.json")))
    depth = np.load(os.path.join(cap, "depth.npy"))
    seg = cv2.imread(os.path.join(cap, "seg.png"), -1)
    meta = json.load(open(os.path.join(cap, "meta_data.json")))
    Kc, Tc = np.array(caminfo["K"]), np.array(meta["camera_pose"])
    vv, uu = np.mgrid[:depth.shape[0], :depth.shape[1]]
    pc = np.stack([(uu - Kc[0, 2]) / Kc[0, 0] * depth, (vv - Kc[1, 2]) / Kc[1, 1] * depth, depth], -1)
    pw = pc @ Tc[:3, :3].T + Tc[:3, 3]
    good = (depth > 0.2) & (depth < 3)
    objp = pw[good & (seg == meta["label_map"]["obj_lang"])]
    c0 = objp.mean(0)
    near = pw[good & (seg == 0) & (np.abs(pw[..., 0] - c0[0]) < 0.3) & (np.abs(pw[..., 1] - c0[1]) < 0.3) & (np.abs(pw[..., 2] - c0[2]) < 0.2)][::3]
    G = np.array(json.load(open(os.path.join(R_.dir, "grasps.json")))["grasps"])
    passed = np.array(R_.traj["annotations"]["all_grasps"])
    chosen = np.array(R_.traj["annotations"]["target_grasp_transform"])
    is_ok = [bool((np.abs(passed - g).reshape(len(passed), -1).max(1) < 1e-6).any()) for g in G]
    seg_end = np.cumsum([n for _, n in R_.segs])
    palm = np.array([next(p["transform"] for p in f["parts"] if p["name"] == f"gripper_{R_.side}_rh_p12_rn_base") for f in R_.traj["frames"]])
    tip = palm[:, :3, 3] + 0.12 * palm[:, :3, 2]                   # fingertips ~0.12 m along the tool's +z
    fig = plt.figure(figsize=(18.6, 7.4), dpi=100, facecolor=BG)
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    style3d(ax, f"GraspGenX: {len(G)} grasps (green {sum(is_ok)} given to cuRobo, orange planned)")
    ax.scatter(*near.T, s=1, c="#555555")
    ax.scatter(*objp[::2].T, s=3, c="#e6d23c")

    def hand(g, col, lw, al):
        p, z = g[:3, 3], g[:3, 2]
        ax.plot(*np.stack([p, p + 0.12 * z]).T, color=col, lw=lw, alpha=al)
        ax.scatter(*p, s=10, c=col, alpha=al)
    for g, ok in zip(G, is_ok):
        hand(g, "#35d07f" if ok else "#8a8a8a", 1.6 if ok else 1.0, 0.9 if ok else 0.5)
    hand(chosen, "#ff8c1a", 4, 1)
    lim = lambda c, r: (c - r, c + r)
    ax.set_xlim(*lim(c0[0], 0.2)), ax.set_ylim(*lim(c0[1], 0.2)), ax.set_zlim(c0[2] - 0.1, c0[2] + 0.3)
    ax.view_init(22, -125)
    ax = fig.add_subplot(1, 2, 2, projection="3d")
    style3d(ax, f"cuRobo: planned path of the {R_.arm} hand's fingertips")
    ax.scatter(*near[::2].T, s=1, c="#555555")
    ax.scatter(*objp[::2].T, s=3, c="#e6d23c")
    for lab, (col, a, b) in {"reach": ("#4aa3ff", 0, 2), "straight in": ("#35d07f", 2, 4), "lift": ("#ff8c1a", 6, 8), "fold to carry": ("#ff5fa2", 8, 9)}.items():
        i0, i1 = (seg_end[a - 1] if a else 0), seg_end[b - 1]
        ax.plot(*tip[i0:i1 + 1].T, color=col, lw=3, label=lab)
    ax.scatter(*tip[0], s=40, c="white")
    ax.legend(loc="upper left", facecolor=BG, edgecolor="#555555", labelcolor="white", fontsize=12)
    ax.set_xlim(0.0, 0.9), ax.set_ylim(*((-0.75, 0.15) if R_.side == "r" else (-0.15, 0.75))), ax.set_zlim(0.4, 1.3)
    ax.view_init(20, -125)
    fig.subplots_adjust(0.0, 0.02, 1.0, 0.94, 0.0, 0.0)
    fig.savefig(os.path.join(T, f"plot_grasp_{tag}.png"), facecolor=BG)
    plt.close(fig)

    boxes = yaml.safe_load(open(os.path.join(R_.dir, "env.yaml")))["extra_collision"]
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
    for b in sorted(boxes, key=lambda b: order.get(re.sub(r"_\d+$", "", b["name"]), 1)):
        base = re.sub(r"_\d+$", "", b["name"])
        xy, z0, z1 = box_corners(b)
        col = {"table": "#ffd23c", "map_desk": "#ff8c3c", "map_rack": "#c878ff", "map_behind": "#ff5050"}.get(base, "#8c8c8c")
        lab = {"table": "table slab (seen by the head camera)", "map_desk": "desk, floor to top (Nav2 map)", "map_rack": "rack (Nav2 map)",
               "map_wall": "wall tiles (Nav2 map)", "map_behind": "no-go box behind the base"}.get(base, base)
        a1.add_patch(plt.Polygon(xy, closed=True, fc=col + "55", ec=col, lw=2, label=None if lab in seen_lab else lab))
        seen_lab.add(lab)
        a2.add_patch(plt.Rectangle((xy[:, 0].min(), z0), np.ptp(xy[:, 0]), z1 - z0, fc=col + "33", ec=col, lw=2))
    a1.add_patch(plt.Rectangle((FOOT[0], FOOT[2]), FOOT[1] - FOOT[0], FOOT[3] - FOOT[2], fc="none", ec="#4aa3ff", lw=2.5, label="robot footprint"))
    a2.plot([FOOT[0], FOOT[1]], [0, 0], color="#4aa3ff", lw=4)
    for ax, k in ((a1, 1), (a2, 2)):
        ax.plot(tip[:, 0], tip[:, k], color="white", lw=2.5, label="planned fingertip path" if k == 1 else None)
        ax.scatter([float(R_.found[0])], [float(R_.found[k])], s=90, c="#e6d23c", zorder=5, label="object (C-RADIO)" if k == 1 else None)
    a1.set_xlim(-2.2, 2.9), a1.set_ylim(-2.2, 1.9)
    a2.set_xlim(-2.2, 2.9), a2.set_ylim(0, 1.95)
    a1.legend(loc="lower left", facecolor=BG, edgecolor="#555555", labelcolor="white", fontsize=11)
    fig.subplots_adjust(0.04, 0.06, 0.99, 0.93, 0.08, 0.0)
    fig.savefig(os.path.join(T, f"plot_boxes_{tag}.png"), facecolor=BG)
    plt.close(fig)
    return caminfo


def why_no_path(R_, d):
    """What each plan try at a stand that gave no usable plan ended with, same outcomes joined: [text, ...]."""
    out = {}
    for n, seed, txt in d.tries:
        zf = re.search(r"Height filter \(fingertips at (\d+)-(\d+)% of the object's ([\d.]+) m\): (\d+)/(\d+) grasps", txt)
        sq = re.search(r"Square filter \([^)]*\): (\d+)/(\d+) grasps", txt)
        mesh = re.search(r"Gripper-mesh check: (\d+) of", txt)
        if "the check refused this plan" in txt:
            lim = re.search(rf"JOINT NEAR ITS LIMIT: (arm_{R_.side}_joint\d) goes ([-\d.]+)\.\.([-\d.]+) \(limits ([-\d.]+)\.\.([-\d.]+)\)", CONSOLE)
            key = ("a plan, refused by the check before sending" +
                   (f" ({lim.group(1)} would go {lim.group(2)}..{lim.group(3)}, its limits are {lim.group(4)}..{lim.group(5)})" if lim else ""))
        elif zf and zf.group(4) == "0":
            key = f"no candidate with the fingertips at {zf.group(1)}-{zf.group(2)}% of the object's height"
        elif sq and sq.group(1) == "0":
            key = "no level, centred candidate left after the grasp rules"
        elif "carry plan failed" in txt:
            key = "a grasp planned, but no fold-to-carry path with the held object attached"
        elif "All plan_grasp strategies failed" in txt:
            key = "cuRobo found no path to any of the candidates" + (f" ({mesh.group(1)} on that try)" if mesh and False else "")
        else:
            key = "no trajectory"
        out.setdefault(key, []).append(str(n))
    return [f"{'try' if len(v) == 1 else 'tries'} {', '.join(v)}: {k}" for k, v in out.items()]


def corr_caps(R_, d, n2, t_first):
    caps = []
    for k in range(d.nl):
        a = d.look_t[k] if k else t_first
        caps.append((a, d.seen[k][0], f"{n2}  Camera-guided correction, look {k + 1} of {d.nl}: one head-camera frame, C-RADIO finds the object",
                     f"Wanted for the {R_.arm} arm: the object at ({R_.want[0]}, {R_.want[1]}) m (forward, left) from the base."))
        nxt = d.look_t[k + 1] if k < d.nl - 1 else 9e18
        res = f"-> turn {d.align[k][0]} deg, drive {d.align[k][1]} m" if k < d.nl - 1 else "-> close enough, no more driving"
        caps.append((d.seen[k][0], nxt, f"{n2}  Look {k + 1}: object seen at ({d.seen[k][1]}, {d.seen[k][2]}) m, wanted ({R_.want[0]}, {R_.want[1]})  {res}",
                     "The base turns and drives a little; then it looks again." if k < d.nl - 1 else
                     "From here the arm plan starts: one more head-camera frame."))
    return caps


def corr_pane(R_, d, t_trail, first_goal=None):
    looks = [cv2.imread(os.path.join(R_.dir, f"{d.lk}look{k + 1}", "capture", "obj_lang_overlay.png")) for k in range(d.nl)]

    def pane(t):
        k = sum(1 for x in d.seen if x[0] <= t) - 1
        goal = (float(d.align[k][2]), float(d.align[k][3]), math.radians(float(d.align[k][4]))) if 0 <= k < len(d.align) else (first_goal if k < 0 else None)
        f = nav_pane(R_.vc, t, t_trail, goal)
        if k >= 0:
            inset(f, looks[k], f"look {k + 1}: C-RADIO mask")
        return f
    return pane


def one_object(R_, tag, t_in, holding):
    """Drive to the stand, the camera-guided correction (and, when a stand gives no arm path, the move to another stand),
    the cards and the pick of one object. Returns when the pick piece ends."""
    cap = os.path.join(R_.dir, "capture")
    hold_txt = f", '{holding}' in the other hand" if holding else ""
    d0 = R_.stands[0]
    R_.vc = View(max(-0.1, R_.obj[0] - 2.0), -2.6, 240, PW, PH)     # close-up for the corrections: 4 m wide, the object in it
    ta, tb = max(t_in, PHONE_T0 + 0.1), d0.go[1] + 1.5
    s1 = pose_at(d0.go[1] + 1.0)
    d_stand = math.hypot(s1[0] - d0.stand[0], s1[1] - d0.stand[1])
    n1 = step()
    run_piece(f"{tag}2", ta, tb, SP_DRIVE, TOP, lambda t: nav_pane(VD, t, ta, d0.stand), [
        (0, 9e18, f"{n1}  Nav2 drives to a stand for the {R_.arm} arm at '{R_.query}'{hold_txt}",
         f"Stand picked from the scene graph and the costmap: ({d0.stand[0]:.2f}, {d0.stand[1]:.2f}, {math.degrees(d0.stand[2]):.0f} deg), "
         f"path {d0.path} m. Nav2 stops {d_stand:.2f} m from it.")],
        chapter=f"Nav2 drives to the {R_.query} stand")
    # which region is the object (only worth a card when C-RADIO saw more than one)
    n2 = step()
    look1 = cv2.imread(os.path.join(R_.dir, "look1", "capture", "obj_lang_overlay.png"))
    regs = ",  ".join(f"p={p} at ({float(x):.2f}, {float(y):.2f})" for _, x, y, _, p in R_.regions)
    ex = (float(d0.expect[0][0]), float(d0.expect[0][1]))
    dist = [math.hypot(float(x) - ex[0], float(y) - ex[1]) for _, x, y, _, _ in R_.regions]
    strongest = max(range(len(R_.regions)), key=lambda i: float(R_.regions[i][4]))
    took = (f"-> the region {R_.near.group(3)} m from that is taken, not the strongest match" if R_.near else
            f"-> the strongest match is also the nearest to that ({min(dist):.2f} m)" if dist.index(min(dist)) == strongest else "-> the strongest match is taken")
    card(f"{tag}3", 8, [
        (f"{n2}  Which one is it? C-RADIO finds {len(R_.regions)} region{'s' if len(R_.regions) > 1 else ''} that look{'' if len(R_.regions) > 1 else 's'} like '{R_.query}':", 26, 30, "white", FB),
        (regs, 70, 26, "white", FR),
        (f"The scene graph puts node '{R_.name}' at ({ex[0]:.2f}, {ex[1]:.2f}) m (forward, left) from the base",
         850, 30, "white", FK),
        (took, 892, 28, "white", FB),
        (f"Seen at ({d0.seen[0][1]}, {d0.seen[0][2]}) m. Cyan = the region taken (first head-camera frame at the stand).", 940, 26, GREY, FR)],
        look1, (320, 116, 1280, 716), chapter=f"Scene graph picks the {R_.query} among the camera's regions")
    td = d0.seen[-1][0] + (3.0 if d0.align else 8.0)
    run_piece(f"{tag}4", tb, td, SP_LOOK, TOP.replace("view", "view (close-up)").replace("afterwards ", ""), corr_pane(R_, d0, tb),
              corr_caps(R_, d0, n2, tb), chapter=f"Camera-guided correction of the stand ({R_.query})")
    # a stand that gave no arm path: one card, then the base moves to the next stand and corrects there
    for prev, d in zip(R_.stands[:-1], R_.stands[1:]):
        nx = step()
        why = why_no_path(R_, prev)
        lastlook = cv2.imread(os.path.join(R_.dir, f"{prev.lk}look{prev.nl}", "capture", "obj_lang_overlay.png"))
        card(f"{tag}4n{d.j}", 9, [
            (f"{nx}  From this stand no arm path passed: {len(prev.tries)} sets of GraspGenX candidates were tried, nothing was sent to the arm", 30, 28, "white", FB),
            (";   ".join(why), 78, 24, "white", FR),
            (f"-> the base moves to another stand around the object: ({d.stand[0]:.2f}, {d.stand[1]:.2f}, {math.degrees(d.stand[2]):.0f} deg), path {d.path} m", 880, 30, "white", FB),
            (f"Picked the same way, from where the camera saw the object, leaving out the direction just tried ({float(prev.lidar[2]):.0f} deg). "
             "The picture: the last look at this stand.", 930, 25, GREY, FR)],
            lastlook, (320, 130, 1280, 716), chapter=f"No arm path from this stand: another stand ({R_.query})")
        t0 = (d.go[0] if d.go else d.t_stand) - 2.0
        t1 = d.seen[-1][0] + (3.0 if d.align else 8.0)
        caps = [(0, d.look_t[0], f"{nx}  Nav2 moves the base to the other stand for the {R_.arm} arm{hold_txt}",
                 f"({d.stand[0]:.2f}, {d.stand[1]:.2f}, {math.degrees(d.stand[2]):.0f} deg), path {d.path} m.")] + corr_caps(R_, d, nx, d.look_t[0])
        run_piece(f"{tag}4m{d.j}", t0, t1, SP_LOOK, TOP.replace("view", "view (close-up)").replace("afterwards ", ""),
                  corr_pane(R_, d, t0, d.stand), caps,
                  note=f"cut: {hms(td)} - {hms(t0)} (lidar match, capture, {len(prev.tries)} plan tries) is shown as the card, not as footage",
                  chapter=f"The other stand and its correction ({R_.query})")
    caminfo = plots(R_, tag) if want(f"{tag}6a") or want(f"{tag}6b") else json.load(open(os.path.join(cap, "camera_info.json")))
    box = (320, 110, 1280, 716)
    n3 = step()
    card(f"{tag}5", 6, [
        (f"{n3}  One RGB-D frame from the corrected stand (ZED Mini, {caminfo['width']}x{caminfo['height']}); C-RADIO scores every patch for "
         f"'{R_.query}' against {R_.against}", 40, 26, "white", FB),
        (f"FOUND on the table, p={R_.found_p}: {R_.found_px} px, centre ({R_.found[0]}, {R_.found[1]}, {R_.found[2]}) m from the base", 880, 30, "white", FB),
        ("Everything the arm does next is planned from this one frame. The mask is grown to the object's outline with the depth image.", 934, 26, GREY, FR)],
        cv2.imread(os.path.join(cap, "obj_lang_overlay.png")), box, chapter=f"C-RADIO finds the {R_.query} from the words")
    # the filters this run applied, in the order they ran
    fl = []
    if R_.f_horiz:
        fl.append(f"side grasps (<= {R_.f_horiz.group(1)} deg) {R_.f_horiz.group(2)}")
    if R_.f_vert:
        fl.append(f"from above (>= {R_.f_vert.group(1)} deg down) {R_.f_vert.group(2)}")
    if R_.f_side:
        fl.append(f"{R_.f_side.group(1)} arm's own side or front {R_.f_side.group(3)}")
    if R_.f_z:
        fl.append(f"fingertips at {R_.f_z.group(1)}-{R_.f_z.group(2)}% of its height {R_.f_z.group(4)}")
    if R_.f_sq:
        fl.append(f"level and centred ({R_.f_sq.group(1)} deg, {R_.f_sq.group(2)} mm) {R_.f_sq.group(3)}")
    fl.append(f"gripper mesh clear {R_.f_mesh[0]}")
    n4, n5 = step(), step()
    tries = "; ".join(R_.try_txt)
    card(f"{tag}6a", 10, [
        (f"{n4}  GraspGenX proposes grasps for the RH-P12-RN on the seen points only: {R_.f_coll[1]} candidates, {R_.f_coll[0]} clear of the scene", 30, 27, "white", FB),
        ("Kept:  " + "  ->  ".join(fl), 80, 24, "white", FR),
        (f"{n5}  cuRobo, {tries + '; ' if tries else ''}try {R_.tries[-1][0]}: the grasp with conf {R_.conf} plans with strategy "
         f"'{R_.strat} (a={R_.a_cm}, lift={R_.lift_cm})'", 944, 26, "white", FB),
        (f"= reach to {R_.a_cm} cm before the grasp, straight in, close, lift {R_.lift_cm} cm, fold to the carry pose: {len(R_.q)} waypoints", 990, 24, GREY, FR),
        ((f"The fold is planned with the held object attached to the hand: {R_.attach.group(3)} spheres from the fingertips ({R_.attach.group(1)} m) "
          f"down past the table top ({R_.attach.group(2)} m)" if R_.attach and R_.carry_on else ""), 1026, 24, GREY, FR)],
        cv2.imread(os.path.join(T, f"plot_grasp_{tag}.png")), (30, 130, 1860, 740), chapter=f"GraspGenX candidates + cuRobo plan ({R_.query})")
    card(f"{tag}6b", 8, [
        (f"{n5}  cuRobo plans around {R_.n_box} obstacle boxes: the table slab the camera saw + desk, rack, walls and a no-go box from the Nav2 map",
         40, 27, "white", FB),
        (f"Checked before sending: clear of every box; hand {R_.chk_obj[0]} m from the object on the way in (needed {R_.chk_obj[1]}); "
         f"held object {R_.chk_held[0]} m above the top after the lift (needed {R_.chk_held[1]})", 940, 27, "white", FB),
        (f"The map boxes are placed with the lidar's estimate of where the robot stands ({R_.lidar[0]}, {R_.lidar[1]}, {float(R_.lidar[2]):.0f} deg, "
         f"match score {R_.lidar[3]}). Lowest point of the arm on the way: {R_.lowest} m.", 990, 24, GREY, FR)],
        cv2.imread(os.path.join(T, f"plot_boxes_{tag}.png")), (30, 130, 1860, 740), chapter=f"Obstacle boxes and the checks before sending ({R_.query})")
    n6, n7, n8, n9, n10 = step(), step(), step(), step(), step()
    what = {
        "go_to_pre_grasp_pose": f"{n6}  cuRobo: collision-free reach of the {R_.arm} arm to {R_.a_cm} cm before the grasp",
        "hold_at_pre_grasp": f"{n6}  cuRobo: collision-free reach of the {R_.arm} arm to {R_.a_cm} cm before the grasp",
        "go_from_pre_grasp_to_grasp_pose": f"{n7}  Straight in along the grasp approach (GraspGenX pose)",
        "hold_at_grasp": f"{n7}  Straight in along the grasp approach (GraspGenX pose)",
        "close_fingers": f"{n8}  RH-P12-RN closes, then holds before lifting",
        "hold_after_close": f"{n8}  RH-P12-RN closes, then holds before lifting",
        "lift_object": f"{n9}  Lifts {R_.lift_cm} cm (cuRobo, collision-checked)",
        "hold_after_lift": f"{n9}  Lifts {R_.lift_cm} cm (cuRobo, collision-checked)",
        "carry": f"{n10}  Folds the {R_.arm} arm to the carry pose, object in hand",
    }
    small = {n7: f"Planned grasp: approach {R_.g_elev:.0f} deg below horizontal, fingertips {R_.g_tip:.2f} m above the table top.",
             n6: f"The plan is sent to the arm at {R_.speed} speed: {R_.n_pts} points over {R_.exe_s} s.",
             n8: f"Measured after closing: gripper_{R_.side}_joint1 stopped at {R_.grip_rad} rad of the commanded {R_.grip_cmd} -> something is in the hand.",
             n9: "Sent only after the gripper check said it is holding.",
             n10: f"Carry pose from the plan: {R_.arm}-arm joints ({R_.carry}) rad. Planned with the held object attached to the hand."}
    tp0, tp1 = R_.t_g1 - 2.0, R_.t_arm_end + 1.5
    caps, k = [], 0
    for name, n in R_.segs:
        text = what[name]
        a, b = R_.row_time(k), R_.row_time(min(k + n, len(R_.q) - 1))
        if caps and caps[-1][2] == text:
            caps[-1][1] = b
        else:
            caps.append([a, b, text, small[int(text.split("  ")[0])]])
        k += n
    caps[0][0], caps[-1][1] = 0, 9e18
    R_.pick_caps, R_.tp0 = caps, tp0
    note = f"cut: {hms(R_.seen[-1][0] + 3.0)} - {R_.t_exec} (lidar match, capture, planning) is shown as the cards, not as footage"
    run_piece(f"{tag}7", tp0, tp1, SP_ARM, HEAD, head_frame, caps, note=note, chapter=f"PICK {R_.query}")
    return tp1


t_a = one_object(A, "a", A.go[0] - 2.5, None)
t_b = one_object(B, "b", t_a, A.query)

# --- to the box with both, the look at the box, then each arm puts its object in
VB = View(HOME[0] - 2.1, HOME[1] - 1.0, 240, PW, PH)               # close-up at the box stand
nb = step()
te = BACK[1] + 1.5
END_POSE = pose_at(BACK[1] + 1.0)
dist_home = math.hypot(END_POSE[0] - HOME[0], END_POSE[1] - HOME[1])
run_piece("c8", t_b, te, SP_BACK, TOP, lambda t: nav_pane(VD, t, t_b, HOME), [
    (0, 9e18, f"{nb}  Nav2 drives to the stand in front of the box ({HOME[0]:.2f}, {HOME[1]:.2f}) with one object in each hand",
     f"Path {PATHB} m. Nav2 stops at ({END_POSE[0]:.2f}, {END_POSE[1]:.2f}), {dist_home:.2f} m from that stand.")],
    chapter="Nav2 drives to the box holding both objects")
nl = step()
bl = [cv2.imread(os.path.join(BOXDIR, f"look{k + 1}", "capture", "obj_bin_overlay.png")) for k in range(len(BOX_SEEN))]
caps = []
for k in range(len(BOX_SEEN)):
    a_ = BOX_LOOK_T[k] if k else 0
    caps.append((a_, BOX_SEEN[k][0], f"{nl}  At the box, look {k + 1} of {len(BOX_SEEN)}: one head-camera frame, C-RADIO finds '{BOX_QUERY}'",
                 f"The box is not in the scene graph. Wanted: its near wall {BOX_WANT[0]} m ahead of the base, its middle straight ahead."))
    nxt = BOX_LOOK_T[k + 1] if k < len(BOX_SEEN) - 1 else 9e18
    res = f"-> turn {BOX_ALIGN[k][0]} deg, drive {BOX_ALIGN[k][1]} m" if k < len(BOX_SEEN) - 1 else "-> close enough, no more driving"
    caps.append((BOX_SEEN[k][0], nxt, f"{nl}  Look {k + 1}: near wall seen at ({BOX_SEEN[k][1]}, {BOX_SEEN[k][2]}) m, wanted ({BOX_WANT[0]}, {BOX_WANT[1]})  {res}",
                 "The base turns and drives a little; then it looks again." if k < len(BOX_SEEN) - 1 else
                 "From here each arm's move over the box is planned, from one more head-camera frame."))


def box_pane(t):
    k = sum(1 for x in BOX_SEEN if x[0] <= t) - 1
    goal = (float(BOX_ALIGN[k][2]), float(BOX_ALIGN[k][3]), math.radians(float(BOX_ALIGN[k][4]))) if 0 <= k < len(BOX_ALIGN) else None
    f = nav_pane(VB, t, te, goal)
    if k >= 0:
        inset(f, bl[k], f"look {k + 1}: C-RADIO mask of the box")
    return f


tl = BOX_SEEN[-1][0] + 3.0
run_piece("d1", te, tl, SP_LOOK, TOP.replace("view", "view (close-up)").replace("afterwards ", ""), box_pane, caps,
          chapter="Camera-guided correction in front of the box")


def tip_path(p):
    """Fingertips (0.12 m along the tool z) of the rows sent to this arm, base_link, by FK on the full URDF at the
    joints of the capture the plan was made from (as tools/aiw_check_traj.py does); cached."""
    out = os.path.join(T, f"box_tip_{p.side}.json")
    if not os.path.exists(out):
        code = ("import json,sys,numpy as np,yourdfpy\n"
                "run,side,urdf,out=sys.argv[1:5]\n"
                "u=yourdfpy.URDF.load(urdf,load_meshes=False,build_collision_scene_graph=False)\n"
                "base={j:0.0 for j in u.actuated_joint_names}; base.update({k:v for k,v in json.load(open(run+'/capture/joints.json')).items() if k in base})\n"
                "tips=[]\n"
                "for f in json.load(open(run+'/trajectory.json'))['frames']:\n"
                "    c=dict(base); c.update({f'arm_{side}_joint{k+1}':float(v) for k,v in enumerate(f['joint_position'][:7])}); u.update_cfg(c)\n"
                "    T=u.get_transform(f'gripper_{side}_rh_p12_rn_base','base_link'); tips.append((T[:3,3]+0.12*T[:3,2]).tolist())\n"
                "json.dump(tips,open(out,'w'))\n")
        subprocess.run([GG, "-c", code, p.dir, p.side, os.path.join(REPO, "assets", "robots", "FFW", "ffw_description", "urdf", "ffw_sg2_follower.urdf"), out],
                       check=True, env={**os.environ, "CUDA_VISIBLE_DEVICES": ""})
    return np.array(json.load(open(out)))


def plot_box(p, dpi=100):
    """The box step as cuRobo got it: the box's four walls, the table under it and the map boxes, from above and from
    the side, with the planned fingertip path of the move over the box."""
    tip = tip_path(p)
    n = p.segs[0][1]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(18.6, 7.4), dpi=dpi, facecolor=BG, gridspec_kw={"width_ratios": [1.15, 1]})
    for ax, title in ((a1, "Obstacle boxes from above (base_link: x forward, y left)"), (a2, "From the side (x forward, z up; wall tiles within 0.6 m of the centre line)")):
        ax.set_facecolor(BG)
        ax.set_title(title, color="white", fontsize=15 if ax is a1 else 12, fontweight="bold")
        ax.tick_params(colors="#999999")
        ax.grid(color="#333333")
        ax.set_aspect("equal")
        for sp in ax.spines.values():
            sp.set_color("#555555")
    order = {"map_behind": 0, "map_wall": 1, "map_rack": 2, "map_desk": 3, "table": 4, "bin_wall": 5}
    base_of = lambda nm: "bin_wall" if nm.startswith("bin_wall") else re.sub(r"_\d+$", "", nm)
    seen_lab = set()
    for b in sorted(p.boxes, key=lambda b: order.get(base_of(b["name"]), 1)):
        base = base_of(b["name"])
        xy, z0, z1 = box_corners(b)
        col = {"table": "#ffd23c", "bin_wall": "#35d07f", "map_desk": "#ff8c3c", "map_rack": "#c878ff", "map_behind": "#ff5050"}.get(base, "#8c8c8c")
        lab = {"table": "table under the box, down to the floor (seen by the head camera)", "bin_wall": "the box's four walls (seen by the head camera)",
               "map_desk": "desk (Nav2 map)", "map_rack": "rack (Nav2 map)", "map_wall": "wall tiles (Nav2 map)",
               "map_behind": "no-go box behind the base"}.get(base, base)
        a1.add_patch(plt.Polygon(xy, closed=True, fc=col + "55", ec=col, lw=2, label=None if lab in seen_lab else lab))
        seen_lab.add(lab)
        if base != "map_wall" or (xy[:, 1].min() < 0.6 and xy[:, 1].max() > -0.6):     # side view: not the wall tiles off to the side
            a2.add_patch(plt.Rectangle((xy[:, 0].min(), z0), np.ptp(xy[:, 0]), z1 - z0, fc=col + "33", ec=col, lw=2))
    a1.add_patch(plt.Rectangle((FOOT[0], FOOT[2]), FOOT[1] - FOOT[0], FOOT[3] - FOOT[2], fc="none", ec="#4aa3ff", lw=2.5, label="robot footprint"))
    a2.plot([FOOT[0], FOOT[1]], [0, 0], color="#4aa3ff", lw=4)
    a2.axhline(float(p.rim), color="#35d07f", lw=1, ls="--")
    a2.text(1.62, float(p.rim) + 0.02, f"rim {p.rim} m", color="#35d07f", fontsize=11, ha="right")
    for ax, k in ((a1, 1), (a2, 2)):
        ax.plot(tip[:n, 0], tip[:n, k], color="white", lw=2.5, label=f"planned fingertip path of the {p.arm} hand" if k == 1 else None)
        ax.scatter([tip[0, 0]], [tip[0, k]], s=40, c="white", zorder=5)
        ax.scatter([tip[n - 1, 0]], [tip[n - 1, k]], s=110, c="#ff5fa2", zorder=6, label="fingertips where the gripper opens" if k == 1 else None)
    a1.scatter([float(p.rel[0])], [float(p.rel[1])], s=90, c="#e6d23c", marker="x", zorder=7, label="held object at the release (plan log)")
    a1.set_xlim(-1.0, 1.7), a1.set_ylim(-1.15, 1.15)
    a2.set_xlim(-1.0, 1.7), a2.set_ylim(0, 1.6)
    a1.legend(loc="lower left", facecolor=BG, edgecolor="#555555", labelcolor="white", fontsize=11)
    fig.subplots_adjust(0.04, 0.06, 0.99, 0.93, 0.08, 0.0)
    out = os.path.join(T, f"plot_putbox_{p.side}.png")
    fig.savefig(out, facecolor=BG)
    plt.close(fig)
    return out


t_prev = tl
for p in PUTS:
    Rq = p.R.query
    n1, n2, n3, n4, n5 = step(), step(), step(), step(), step()
    hand = (f"as it grasped, {p.hand.split(', ', 1)[1]} about the vertical" if p.hand.startswith("as grasped") else
            f"forearm level ({p.hand.split(', ', 1)[1]})" if p.hand.startswith("forearm level") else p.hand)
    card(f"e{p.side}1", 7, [
        (f"{n1}  The box, for the {p.arm} arm: one head-camera frame, C-RADIO finds '{BOX_QUERY}'", 34, 30, "white", FB),
        (f"Seen from the base: near wall {p.bx0} m ahead, far wall {p.bx1} m, {p.by0} .. {p.by1} m across, standing at z {p.ztab} m, rim at z {p.rim} m",
         880, 29, "white", FB),
        ("The box is not in the scene graph or the map: cuRobo gets it from this frame as four walls, and the table under it as a block down to the floor.",
         934, 26, GREY, FR)],
        cv2.imread(os.path.join(p.dir, "capture", "obj_bin_overlay.png")), (320, 110, 1280, 716), chapter=f"C-RADIO finds the box ({p.arm} arm)")
    if want(f"e{p.side}2"):
        plot_box(p)
    card(f"e{p.side}2", 9, [
        (f"{n2}  cuRobo plans the {p.arm} arm over the box around {p.n_box} obstacle boxes, '{Rq}' attached to the hand "
         f"({p.n_sph} spheres; it hangs {p.hang} m below the fingertips)", 40, 27, "white", FB),
        (f"Planned: hand {hand}; released {p.behind} m behind the near wall, its lowest point {p.clear} m over the rim = {p.drop} m over the box floor",
         940, 27, "white", FB),
        (f"Checked before sending: clear of every box; over the walls the held object stays {p.chk_rim} m above the rim. "
         f"Lowest point of the arm on the way: {p.lowest} m.", 990, 24, GREY, FR)],
        cv2.imread(os.path.join(T, f"plot_putbox_{p.side}.png")), (30, 130, 1860, 740), chapter=f"cuRobo plan over the box ({p.arm} arm)")
    ends = np.cumsum([k for _, k in p.segs])
    i_open, i_fold = int(ends[0]), int(ends[3])
    q0 = ", ".join(f"{v:g}" for v in np.round(p.q[0, :7], 2))
    caps = [[0, p.row_t(i_open), f"{n3}  cuRobo: the {p.arm} arm carries '{Rq}' over the box, held object attached",
             f"Sent at {p.speed} speed: {p.n_pts} points over {p.exe_s} s. Over the walls the held object stays {p.chk_rim} m above the rim."],
            [p.row_t(i_open), p.row_t(i_fold), f"{n4}  Over the opening the gripper opens: the object drops about {p.drop} m to the box floor",
             f"Released {p.behind} m behind the near wall, over ({p.rel[0]}, {p.rel[1]}) m from the base. Dropped in, not set down."],
            [p.row_t(i_fold), 9e18, f"{n5}  The {p.arm} arm folds back the same way, hand open",
             f"Back to the carry pose ({q0}) rad."]]
    p.caps, p.tp0 = caps, p.t0 - 2.0
    tp1 = p.t_end + 1.5
    run_piece(f"e{p.side}3", p.tp0, tp1, SP_ARM, HEAD, head_frame, caps,
              note=f"cut: {hms(t_prev)} - {hms(p.tp0)} (lidar match, capture, planning) is shown as the cards, not as footage",
              chapter=f"The {p.arm} arm puts the {Rq} in the box")
    t_prev = tp1

drops = " and ".join(sorted({p.drop for p in PUTS}))
card("p9", 11, [
    ("Two objects fetched and put into a box from one sentence", 250, 52, "white", FB),
    ("scene graph (where)  ->  Nav2 (drive)  ->  C-RADIO (find)  ->  GraspGenX (grasp)  ->  cuRobo (motion)  ->  twice  ->  Nav2  ->  C-RADIO (box)  ->  cuRobo (into the box)",
     360, 28, "white", FR),
    (f"{int(TOTAL_S) // 60} min {int(TOTAL_S) % 60} s from the first wheel command to the end of the last arm motion ({hms(A.go[0])} - {hms(T_END)}). "
     "Nothing was teleoperated.", 440, 28, GREY, FR),
    ("Limits: this is one run. For each object the first stand gave no arm path that passed the check; the base moved to a second stand and planned there.",
     530, 26, GREY, FR),
    (f"The objects are released {drops} m above the box floor: dropped in, not set down.", 574, 26, GREY, FR),
    ("What the other hand holds is not in the arm planner's model:", 618, 26, GREY, FR),
    ("while picking the second object the left arm touched the bottle held in the right hand; it stayed in the hand.", 654, 26, GREY, FR),
    ("The box and its table are known only from the head camera's frames. The Nav2 pane is drawn afterwards from the recorded topics.", 698, 26, GREY, FR)],
    chapter="Result and limits")

# ------------------------------------------------------------------ join, and the YouTube text
open(os.path.join(T, "concat.txt"), "w").write("".join(f"file '{os.path.join(T, n)}.mp4'\n" for n, _ in PARTS))
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", os.path.join(T, "concat.txt"),
                "-c", "copy", "-movflags", "+faststart", OUT], check=True)


def dur(p):
    return float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", p],
                                capture_output=True, text=True).stdout)


mmss = lambda x: f"{int(x) // 60}:{int(x) % 60:02d}"
chap, k = [], 0.0
for name, label in PARTS:
    if label:
        chap.append((k, label))
    k += dur(os.path.join(T, name + ".mp4"))


def obj_txt(R_):
    last = lambda d: f"({d.seen[-1][1]}, {d.seen[-1][2]})"
    d0 = R_.stands[0]
    out = (f"'{R_.query}', {R_.arm} arm (scene-graph node at map ({R_.obj[0]:.2f}, {R_.obj[1]:.2f}))\n"
           f"- Stand: Nav2 to a stand picked from that position and the costmap (path {d0.path} m); camera-guided correction: object at {last(d0)} m "
           f"from the base (wanted ({R_.want[0]}, {R_.want[1]})).")
    for prev, d in zip(R_.stands[:-1], R_.stands[1:]):
        out += (f" No arm path passed there in {len(prev.tries)} tries, so the base moved to another stand (path {d.path} m), corrected to {last(d)}.")
    out += (f"\n- See and grasp: C-RADIO p={R_.found_p} on one head-camera RGB-D frame; GraspGenX {R_.f_coll[1]} candidates, {R_.f_coll[0]} clear of the scene, "
            f"{R_.f_mesh[0]} left after the grasp rules.\n"
            f"- Motion: cuRobo plans reach, straight-in grasp, {R_.lift_cm} cm lift and the fold to a carry pose around {R_.n_box} obstacle boxes, the fold with the "
            f"held object attached to the hand; checked before sending. {float(R_.exe_s):.0f} s at {R_.speed} speed; the gripper stops at {R_.grip_rad} rad of "
            f"the commanded {R_.grip_cmd}, so it is holding.")
    return out


def put_txt(p):
    hand = "as it grasped, turned about the vertical" if p.hand.startswith("as grasped") else "with the forearm level" if p.hand.startswith("forearm level") else p.hand
    return (f"- {p.arm.capitalize()} arm ('{p.R.query}'): near wall {p.bx0} m ahead, rim at z {p.rim} m, {p.n_box} obstacle boxes. Planned {hand}: "
            f"{p.chk_rim} m above the rim over the walls, released {p.behind} m behind the near wall, {p.drop} m above the box floor. {float(p.exe_s):.0f} s at {p.speed} speed.")


SHORT = {"The sentence": "The sentence", "Scene graph: where the two objects are": "Scene graph"}
for R_, nm in ((A, "bottle"), (B, "container")):
    SHORT.update({f"Nav2 drives to the {R_.query} stand": f"Nav2 drives to the {nm}",
                  f"Camera-guided correction of the stand ({R_.query})": f"Camera-guided correction ({nm})",
                  f"No arm path from this stand: another stand ({R_.query})": f"No arm path here: another stand ({nm})",
                  f"GraspGenX candidates + cuRobo plan ({R_.query})": f"GraspGenX + cuRobo plan ({nm})",
                  f"PICK {R_.query}": f"{R_.arm.capitalize()} arm picks the {nm}"})
for p_ in PUTS:
    SHORT.update({f"C-RADIO finds the box ({p_.arm} arm)": f"{p_.arm.capitalize()} arm: the box and the plan",
                  f"The {p_.arm} arm puts the {p_.R.query} in the box": f"{p_.arm.capitalize()} arm: into the box"})
SHORT.update({"Nav2 drives to the box holding both objects": "Nav2 drives to the box, both hands full",
              "Camera-guided correction in front of the box": "Camera-guided correction at the box", "Result and limits": "Result and limits"})
chap = [(a_, SHORT[b_]) for a_, b_ in chap if b_ in SHORT]

boxlook = "; ".join([f"({BOX_SEEN[k][1]}, {BOX_SEEN[k][2]}) -> turn {BOX_ALIGN[k][0]} deg, drive {BOX_ALIGN[k][1]} m" for k in range(len(BOX_SEEN) - 1)] +
                    [f"({BOX_SEEN[-1][1]}, {BOX_SEEN[-1][2]}) -> close enough"])
caminfo = json.load(open(os.path.join(A.dir, "capture", "camera_info.json")))
DESC = f"""A ROBOTIS AI Worker (FFW-SG2) is given one sentence -- "{SENTENCE}" -- plus a scene graph of the room and a Nav2 map. It drives to the first object, picks it up with its {A.arm} arm, drives to the second, picks that up with its {B.arm} arm, drives to a box with one object in each hand and puts both in. Real robot, nothing in this run is teleoperated.

The scene graph (Hydra DSG, {len(NODES)} tabletop objects) says where to drive and which camera region is the object; grasps and the box come from the head camera.

1. {obj_txt(A)}

2. {obj_txt(B)}

3. To the box: Nav2 drives to the stand in front of it (path {PATHB} m). The box is not in the scene graph: C-RADIO finds '{BOX_QUERY}' in the head camera and the base lines up on its near wall (wanted ({BOX_WANT[0]}, {BOX_WANT[1]}) m; seen {boxlook}).

4. Into the box: cuRobo gets the box as four walls and its table as a block from one more camera frame and plans each arm over it with the held object attached; then open, fold back.
{chr(10).join(put_txt(p) for p in PUTS)}

Total: {int(TOTAL_S) // 60} min {int(TOTAL_S) % 60} s from the first wheel command to the end of the last arm motion. Shown: drives x{SP_DRIVE}, corrections x{SP_LOOK}, arms x{SP_ARM}; planning is shown as cards.

Limits: one run. Each object needed a second stand. The objects are dropped into the box from {drops} m, not set down. What the other hand holds is not in the arm planner's model: while picking the second object the left arm touched the bottle held in the right hand (it stayed in the hand). The Nav2 pane is not RViz: it is drawn afterwards from the recorded topics.

Setup: ROBOTIS AI Worker FFW-SG2 (swerve base, two 7-DoF arms, RH-P12-RN grippers), head ZED Mini {caminfo['width']}x{caminfo['height']}.

References
- Hydra: https://github.com/MIT-SPARK/Hydra
- Nav2: https://github.com/ros-navigation/navigation2
- C-RADIO: https://github.com/NVlabs/RADIO
- GraspGenX: https://github.com/NVlabs/GraspGen
- cuRobo: https://github.com/NVlabs/curobo
- AI Worker: https://github.com/ROBOTIS-GIT/ai_worker

Chapters
{chr(10).join(f"{mmss(a)} {b}" for a, b in chap)}

#ROS2 #robotics #manipulation #mobilemanipulation #bimanual #AIWorker #ROBOTIS #NVIDIA #Nav2 #scenegraph #cuRobo #GraspGen #CRADIO #languagegrounding #grasping
"""
TXT = f"""========================================
YouTube - Title & Description
Video: {TITLE}.mp4 (1920x1080, 30 fps, ~{dur(OUT):.0f} s)
========================================


[ TITLE ]

{TITLE}


[ DESCRIPTION ]

{DESC}"""
yt = os.path.join(OUT_DIR, CFG.get("youtube_txt", "youtube_title_description_box.txt"))
open(yt, "w").write(TXT.replace("->", "\u2192").replace("<", "").replace(">", ""))   # YouTube refuses angle brackets in a description
print(f"[fetch2box_video] {OUT} ({dur(OUT):.1f} s)")
print(f"[fetch2box_video] {yt}: description {len(DESC.strip())} characters" + ("  ** OVER 5000 **" if len(DESC.strip()) >= 5000 else ""))
