# One explained video of a finished AI Worker run, in the shape of the G1 ones (g1-factory-tidy
# grasp/compose_drill_v7_wb.sh): the sentence, what the head camera saw, what the words found, what GraspGenX proposed
# and cuRobo planned, then the run with each stage captioned from the trajectory's own segments, then an end card.
# A run made with NAV=1 (tools/aiw_sim_ros_run.sh) starts with the drive: how the Nav2 map was made, then Nav2 taking the robot
# from its start to the desk (tools/aiw_nav_video.py beside Isaac's own views).
# Every number on screen is read from the run's logs.
#
#   env_isaaclab:  python tools/aiw_explain_video.py RUN_DIR "Pick up the bottle on the desk and put it back." OUT_DIR TITLE
# writes OUT_DIR/<TITLE>.mp4 and OUT_DIR/youtube_title_description.txt (title, description, chapters from the pieces)
import json
import math
import os
import re
import subprocess
import sys
import tempfile

RUN, SENTENCE, OUT_DIR, TITLE = os.path.abspath(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4]
OUT = os.path.join(OUT_DIR, TITLE + ".mp4")
G1 = "/home/sehoon/Documents/GitHub/g1-factory-tidy"
PY = sys.executable
F = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FR = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
V = ["-r", "30", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20"]
T = tempfile.mkdtemp(prefix="explain_", dir=RUN)   # the pieces stay with the run
CAP = os.path.join(RUN, "capture")
log = open(os.path.join(RUN, "stdout.log"), errors="ignore").read() + open(os.path.join(RUN, "e2e.log"), errors="ignore").read()


def esc(s):
    return s.replace("\\", "\\\\").replace(":", "\\:").replace("'", "’").replace("%", "\\%")


def sub(text, t0, t1, y, size=34):
    return (f"drawtext=fontfile={F}:text='{esc(text)}':x=(w-text_w)/2:y={y}:fontsize={size}:fontcolor=white:"
            f"box=1:boxcolor=black@0.55:boxborderw=14:enable='between(t,{t0:.2f},{t1:.2f})'")


def ff(*a):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", *a], check=True)


def still(img, sec, out, *subs):
    ff("-loop", "1", "-t", str(sec), "-i", img, "-filter_complex",
       "[0:v]scale=1920:1080:force_original_aspect_ratio=decrease,pad=1920:1080:(ow-iw)/2:(oh-ih)/2:black,"
       + ",".join(subs) + "[out]", "-map", "[out]", *V, out)


def card(out, sec, lines):
    vf = ",".join(f"drawtext=fontfile={f}:text='{esc(t)}':x=(w-text_w)/2:y=(h-text_h)/2+{dy}:fontsize={s}:fontcolor={c}"
                  for t, f, s, c, dy in lines)
    ff("-f", "lavfi", "-t", str(sec), "-i", "color=c=black:s=1920x1080:r=30", "-vf", vf, *V, out)


# --- what the run says about itself
def found(label):
    m = re.search(rf"^FOUND {label} (\d+) ([-\d.]+) ([-\d.]+) ([-\d.]+)", log, re.M)
    return m and (int(m.group(1)), [float(m.group(i)) for i in (2, 3, 4)])


def query_of(label):     # the words and the score of the region find_by_text chose
    for q in re.findall(r"\[text\] '([^']+)' wins", log):
        regs = re.findall(rf"\[text\]   '{re.escape(q)}' region .*? p=([\d.]+), on .*?, (\d+) px grown\)", log)
        n = found(label)
        if n and any(int(px) == n[0] for _, px in regs):
            return q, max(float(p) for p, px in regs if int(px) == n[0])
    return None, None


obj_q, obj_p = query_of("obj_lang")
bin_q, bin_p = query_of("obj_bin") if found("obj_bin") else (None, None)
moe = re.search(r"\[graspmoe\] (\d+) total grasps \(diffusion=(\d+), OBB=(\d+)", log)
kept = re.search(r"GraspGen returned (\d+) grasps; conf range \[([\d.]+), ([\d.]+)\]", log)
chosen = re.search(r"grasp idx=\d+ \(conf=([\d.]+)\) '([^']+)' -> status=Planning to lift pose succeeded", log)
segs = [(n, int(k)) for n, k in re.findall(r"(\w+)=(\d+)", re.search(r"Segments: (.*)", log).group(1))]
res = json.load(open(os.path.join(RUN, "result.json")))
low = re.search(r"lowered the tool to z [\d.]+, object bottom ([\d.]+) m over the bin bottom", log)
low_cm = float(low.group(1)) * 100 if low else None
fps = 30
NAV = os.path.exists(os.path.join(RUN, "nav_viz.mp4"))
if NAV:
    nav = [json.loads(l) for l in open(os.path.join(RUN, "nav_log.jsonl"))]
    nav_a, nav_b = json.load(open(os.path.join(RUN, "nav_viz.mp4.range.json")))
    nav_pts = [r["pose"] for r in nav if nav_a / fps <= r["t"] <= nav_b / fps]
    nav_m = sum(math.hypot(q[0] - p_[0], q[1] - p_[1]) for p_, q in zip(nav_pts, nav_pts[1:]))
    nav_s = (nav_b - nav_a) / fps
    gx, gy, gyaw = [float(v) for v in re.search(r"goal \(([-\d.]+), ([-\d.]+), ([-\d.]+) rad\)", open(os.path.join(RUN, "nav_goal.log")).read()).groups()]
    nav_err = math.hypot(nav_pts[-1][0] - gx, nav_pts[-1][1] - gy)
    nav_from = nav_pts[0]

# --- 0. the sentence
card(f"{T}/p0.mp4", 4, [
    (SENTENCE, F, 50, "white", -60),
    ("Input: one head-camera RGB-D frame + this sentence. No object labels, no coordinates.", FR, 32, "gray", 40),
    (("ROBOTIS AI Worker FFW-SG2: drives to the desk with Nav2, then right arm and its own RH-P12-RN gripper"
      if NAV else "ROBOTIS AI Worker FFW-SG2, standing still, right arm, its own RH-P12-RN gripper"), FR, 30, "gray", 95)])

# --- 1. what it saw, what the words found
parts = [f"{T}/p0.mp4"]
NAVCAP = []
if NAV:
    # how the map was made (tools/make_nav2_map.py STAGES=): the warehouse point cloud -> what a lidar at 0.34 m sees -> free floor
    ST = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "maps", "nav2", "stages")
    for k, (img, text) in enumerate([
            ("1_all_points", "Nav 1  The warehouse point cloud seen from above (colour = points per 5 cm cell)"),
            ("2_lidar_slab", "Nav 2  Only the points at the lidars' height (0.2-0.5 m above the floor) - what a 2D lidar would see"),
            ("3_occupied", "Nav 3  Cells with 3+ points are occupied; pinholes in the walls closed"),
            ("4_free_space", "Nav 4  Free = floor the robot can reach inside the walls; the rest stays unknown  ->  map.pgm + map.yaml")]):
        still(os.path.join(ST, img + ".png"), 3.5, f"{T}/pm{k}.mp4", sub(text, 0, 3.5, 40, 30))
        parts.append(f"{T}/pm{k}.mp4")
    # the drive: Nav2's own picture (left), Isaac's chase view and the head camera (right), frames [nav_a, nav_b) of full.mp4
    ff("-i", os.path.join(RUN, "full.mp4"), "-i", os.path.join(RUN, "nav_viz.mp4"), "-filter_complex",
       f"[0:v]trim=start_frame={nav_a}:end_frame={nav_b},setpts=PTS-STARTPTS,split[s][h];"
       "[s]crop=960:540:0:0,scale=840:472[sv];[h]crop=960:540:960:0,scale=840:472[hv];"
       "[sv][hv]vstack,pad=840:1080:0:68:black[r];[1:v]scale=1080:1080[n];[n][r]hstack,"
       + sub(f"Nav 5  Nav2 drives the AI Worker from ({nav_from[0]:.1f}, {nav_from[1]:.1f}) to the desk: {nav_m:.1f} m in {nav_s:.0f} s, "
             f"stops {nav_err * 100:.1f} cm from the goal", 0, nav_s, 1040, 26) + "[out]",
       "-map", "[out]", *V, f"{T}/pnav.mp4")
    parts.append(f"{T}/pnav.mp4")

still(os.path.join(CAP, "rgb.png"), 3, f"{T}/p1a.mp4",
      sub("1  Head camera (ZED Mini, 672x376) - one RGB-D frame and the joint angles at the shutter", 0, 3, 50, 30))
parts.append(f"{T}/p1a.mp4")
if bin_q:
    still(os.path.join(CAP, "obj_bin_overlay.png"), 3.5, f"{T}/p1b.mp4",
          sub(f"1  C-RADIO scores every image patch for '{bin_q}' against table/floor/wall/shelf/arm", 0, 3.5, 50, 30),
          sub(f"FOUND standing on the table, p={bin_p:.2f}  -  named first, so its pixels stay the bin's", 0, 3.5, 990, 30))
    parts.append(f"{T}/p1b.mp4")
still(os.path.join(CAP, "obj_lang_overlay.png"), 3.5, f"{T}/p1c.mp4",
      sub(f"1  C-RADIO scores every image patch for '{obj_q}' against table/floor/wall/shelf/arm", 0, 3.5, 50, 30),
      sub(f"FOUND standing on the table, p={obj_p:.2f}  -  grown to its outline from the depth", 0, 3.5, 990, 30))
parts.append(f"{T}/p1c.mp4")

# --- 2. GraspGenX's candidates on the seen points | cuRobo's planned path (drawn by g1-factory-tidy's render_plan_views)
subprocess.run([PY, f"{G1}/grasp/render_plan_views.py", CAP, os.path.join(RUN, "trajectory.json"), f"{T}/views",
                "--object", "obj_lang", "--base-z", "0", "--palm", "gripper_r_rh_p12_rn_base", "--approach", "2",
                "--frames", "240"], check=True)
ff("-i", f"{T}/views_cloud.mp4", "-i", f"{T}/views_traj.mp4", "-filter_complex",
   "[0:v]scale=940:-2[a];[1:v]scale=940:-2[b];[a][b]hstack=inputs=2,pad=1920:1080:(ow-iw)/2:(oh-ih)/2:black[v];[v]"
   + sub(f"2  GraspGenX (GraspMoE: {moe.group(2)} diffusion + {moe.group(3)} box-face grasps) for the RH-P12-RN "
         f"on the seen points", 0, 8, 60, 30) + ","
   + sub(f"{kept.group(1)} clear the depth scene, conf {kept.group(2)}-{kept.group(3)}; tried highest first", 0, 8, 990, 30)
   + "," + sub(f"3  cuRobo plans approach, straight-in grasp and lift around the depth-image obstacles "
               f"(chosen conf {chosen.group(1)})", 0, 8, 120, 30) + "[out]",
   "-map", "[out]", *V, f"{T}/p2.mp4")
parts.append(f"{T}/p2.mp4")

# --- 3. the run, each stage captioned from trajectory.json's segments
WHAT = {
    "go_to_pre_grasp_pose": "4  cuRobo: collision-free reach to 15 cm before the grasp",
    "hold_at_pre_grasp": "4  cuRobo: collision-free reach to 15 cm before the grasp",
    "go_from_pre_grasp_to_grasp_pose": "5  Straight in along the grasp approach (GraspGenX pose)",
    "hold_at_grasp": "5  Straight in along the grasp approach (GraspGenX pose)",
    "close_fingers": "6  RH-P12-RN closes, then holds 5 s before lifting (GraspGenX hold_after_close)",
    "hold_after_close": "6  RH-P12-RN closes, then holds 5 s before lifting (GraspGenX hold_after_close)",
    "lift_object": "7  Lifts 20 cm straight up (cuRobo, collision-checked)",
    "hold_after_lift": "7  Lifts 20 cm straight up (cuRobo, collision-checked)",
    "lower_object": "8  Sets it back down - the checked lift, played backwards",
    "hold_after_lower": "8  Sets it back down - the checked lift, played backwards",
    "move_to_above_bin": f"8  cuRobo carries it over the '{bin_q}': object centre over the bin, bottom 5 cm over the rim",
    "hold_above_bin": f"8  cuRobo carries it over the '{bin_q}': object centre over the bin, bottom 5 cm over the rim",
    "lower_into_bin": f"9  Lowers it as far as cuRobo finds the wrist clear of the bin walls - "
                      f"{low_cm or 0:.0f} cm over the floor",
    "hold_in_bin": f"9  Lowers it as far as cuRobo finds the wrist clear of the bin walls - "
                   f"{low_cm or 0:.0f} cm over the floor",
    "open_fingers": "10  Opens the fingers" + (" - set down, not dropped" if (low_cm or 0) <= 3 else ""),
    "hold_after_open": "10  Opens the fingers" + (" - set down, not dropped" if (low_cm or 0) <= 3 else ""),
    "retreat": "11  Backs off along the line it came in",
    "retreat_from_bin": "11  Hand back up out of the bin along the same line",
}
ROS = os.path.exists(os.path.join(RUN, "robot", "robot_events.jsonl"))    # run by tools/aiw_sim_ros_run.sh


def stage_caps(t_off):
    caps, t = [], t_off
    for name, n in segs:
        text = WHAT.get(name, name)
        if caps and caps[-1][0] == text:
            caps[-1][2] = t + n / fps
        else:
            caps.append([text, t, t + n / fps])
        t += n / fps
    return caps, t


if not ROS:
    caps, t = stage_caps(0.0)
    filt = ",".join(sub(c, a, b, 40, 34) for c, a, b in caps)
    filt += "," + sub("Isaac Sim  -  side view (left)   |   head camera (right)", 0, t, 1000, 28)
    ff("-i", os.path.join(RUN, "full.mp4"), "-filter_complex",
       f"[0:v]scale=1920:-2,pad=1920:1080:(ow-iw)/2:(oh-ih)/2:black,{filt}[out]", "-map", "[out]", *V, f"{T}/p3.mp4")
    parts.append(f"{T}/p3.mp4")

else:
    # -- the ROS 2 graph the pipeline talked to (ros2 node/topic/action list during the run) as a diagram
    g = open(os.path.join(RUN, "ros_graph.txt")).read()
    sec = {k: [l.split(" [")[0] for l in v.strip().splitlines() if l.startswith("/")]
           for k, v in re.findall(r"## (\w+)\n(.*?)(?=\n## |\Z)", g, re.S)}
    zed = [x for x in sec.get("topics", []) if x.startswith("/zed")]
    acts = sec.get("actions", [])
    rid = lambda x: '"' + x + '"'
    dot = ["digraph G {", 'rankdir=LR; bgcolor="black"; fontcolor="white"; fontname="DejaVu Sans";',
           'node [fontname="DejaVu Sans", fontcolor="white", color="gray70", style="rounded", shape=box, fontsize=16];',
           'edge [color="gray60", fontcolor="gray80", fontname="DejaVu Sans", fontsize=12];',
           'subgraph cluster_robot { label="robot side: Isaac Sim AI Worker behind ROS 2 (on the real robot: '
           'ai_worker ffw_sg2_follower_ai bringup + ZED wrapper)"; color="gray40"; fontcolor="gray80";',
           f'robot [label="{sec.get("nodes", ["/aiw_sim_robot"])[0]}", color="orange"];']
    for x in zed + ["/joint_states"] + acts:
        dot.append(f'{rid(x)} [shape=note, fontsize=13];')
    dot.append("}")
    dot += ['subgraph cluster_pc { label="this PC (RTX 5080): the pipeline"; color="gray40"; fontcolor="gray80";',
            'pose [label="aiw_ros_pose\\nstart pose"]; cap [label="aiw_ros_capture\\none ZED frame + joints"];',
            'plan [label="C-RADIO -> GraspGenX -> cuRobo\\n(no ROS)", color="deepskyblue"];',
            'exe [label="aiw_ros_execute\\nthe plan"]; }']
    for x in zed + ["/joint_states"]:
        dot.append(f"robot -> {rid(x)}; {rid(x)} -> cap;")
    dot.append('cap -> plan; plan -> exe; "/joint_states" -> exe;')
    for x in acts:
        dot.append(f"pose -> {rid(x)} [style=dashed]; {rid(x)} -> robot;")
    dot.append('exe -> "/arm_r_controller/follow_joint_trajectory" [color="orange", penwidth=2, label="trajectory"];')
    rmw = next((json.loads(l) for l in open(os.path.join(RUN, "robot", "ros_events.jsonl")) if '"ros_up"' in l), {})
    dot.append(f'label="ROS 2 Jazzy  -  {rmw.get("rmw", "")}  -  ROS_DOMAIN_ID {rmw.get("domain", "")}"; '
               'labelloc=t; fontsize=22; }')
    open(f"{T}/ros.dot", "w").write("\n".join(dot))
    subprocess.run(["dot", "-Tpng", "-Gdpi=110", f"{T}/ros.dot", "-o", f"{T}/ros.png"], check=True)
    still(f"{T}/ros.png", 6, f"{T}/pros.mp4",
          sub("ROS 2 - the robot is reached only through its topics and actions, as on the real AI Worker", 0, 6, 40, 30))
    parts.append(f"{T}/pros.mp4")

    # -- the run, cut by the robot's own event log: start pose | capture + planning (fast) | the arm executing
    evs = [json.loads(l) for l in open(os.path.join(RUN, "robot", "robot_events.jsonl"))]
    goals = [e for e in evs if e["kind"] == "goal"]
    dones = [e for e in evs if e["kind"] == "done"]
    arm = [e for e in goals if e["controller"] == "arm_r_controller" and e["points"] > 1]
    lift_goal = arm[-1]                                     # the try that held: approach goal, then the lift goal
    exe_goal = arm[-2] if len(arm) >= 2 else arm[-1]
    missed = max(0, (len(arm) - 2) // 2)                    # earlier tries: approach + back out each
    exe_done = next(e for e in dones if e["controller"] == "arm_r_controller" and e["frame"] > lift_goal["frame"])
    pose_end = max(e["frame"] for e in dones if e["controller"] == "lift_controller") + 15
    p0 = max(0, min(e["frame"] for e in goals) - 15) if NAV else 0     # NAV: the drive is its own piece, skip the wait after it
    f1, f2, f3 = pose_end, exe_goal["frame"], exe_done["frame"] + 45
    plan_s = exe_goal["wall"] - next(e for e in dones if e["controller"] == "lift_controller")["wall"]
    speed = max(1.0, (f2 - f1) / 30 / (6.0 + 4.0 * missed))
    full = os.path.join(RUN, "full.mp4")
    clip = lambda a_, b_, out, sp=1.0: ff("-i", full, "-filter_complex",
        f"[0:v]trim=start_frame={a_}:end_frame={b_},setpts=(PTS-STARTPTS)/{sp}[o]", "-map", "[o]", *V, out)
    clip(p0, f1, f"{T}/r0.mp4", 3.0); clip(f1, f2, f"{T}/r1.mp4", speed); clip(f2, f3, f"{T}/r2.mp4")
    open(f"{T}/rc.txt", "w").write("".join(f"file '{T}/r{i}.mp4'\n" for i in range(3)))
    ff("-f", "concat", "-safe", "0", "-i", f"{T}/rc.txt", "-c", "copy", f"{T}/rraw.mp4")
    d0, d1 = (f1 - p0) / 30 / 3.0, (f2 - f1) / 30 / speed       # the start pose shown x3
    # trajectory rows -> video seconds: the approach goal plays rows [0, i_lift), the lift goal from i_lift - 1 on
    rows = json.load(open(os.path.join(RUN, "trajectory.json")))["frames"]
    gq = [r["joint_position"][7] for r in rows]; ic = gq.index(max(gq))
    i_lift = next((i for i in range(ic, len(rows)) if max(abs(x - y) for x, y in
                   zip(rows[i]["joint_position"][:7], rows[ic]["joint_position"][:7])) > 1e-4), len(rows))
    vt = lambda i: d0 + d1 + (i if i < i_lift else lift_goal["frame"] - f2 + i - (i_lift - 1)) / 30
    caps, k = [], 0
    for name, n in segs:
        text = WHAT.get(name, name); a_, b_ = vt(k), vt(min(k + n, len(rows) - 1))
        if caps and caps[-1][0] == text:
            caps[-1][2] = b_
        else:
            caps.append([text, a_, b_])
        k += n
    t = (f3 - f2) / 30 + d0 + d1
    look = (f"1  aiw_ros_capture: one ZED frame + /joint_states, then planning on this PC ({plan_s:.0f} s, "
            f"shown x{speed:.0f})")
    if missed:
        look += f" - {missed} earlier try closed on nothing, backed out and looked again"
    caps = [["0  aiw_ros_pose: ai_worker home pose -> the pick-place pose over the 4 controllers' actions (x3)", 0, d0],
            [look, d0, d0 + d1]] + caps
    grip_t = vt(i_lift - 1)
    ros_line = [("ROS 2  /arm_l, /arm_r, /head, /lift_controller/follow_joint_trajectory  <-  aiw_ros_pose", 0, d0),
                ("ROS 2  aiw_ros_capture  <-  /zed/zed_node/left/image_rect_color, depth/depth_registered, "
                 "camera_info, /joint_states", d0, d0 + d1),
                (f"ROS 2  aiw_ros_execute  ->  /arm_r_controller/follow_joint_trajectory  "
                 f"(goal 1: {exe_goal['points']} points to the closed gripper)", d0 + d1, grip_t),
                (f"ROS 2  /joint_states gripper_r_joint1 short of closed = holding  ->  goal 2: "
                 f"{lift_goal['points']} points, lift and the rest", grip_t, t)]
    filt = ",".join(sub(c, a_, b_, 40, 32) for c, a_, b_ in caps)
    filt += "," + ",".join(sub(c, a_, b_, 960, 24) for c, a_, b_ in ros_line)
    filt += "," + sub("Isaac Sim  -  side view (left)   |   head camera (right)", 0, t, 1020, 22)
    ff("-i", f"{T}/rraw.mp4", "-filter_complex",
       f"[0:v]scale=1920:-2,pad=1920:1080:(ow-iw)/2:(oh-ih)/2:black,{filt}[out]", "-map", "[out]", *V, f"{T}/p3.mp4")
    parts.append(f"{T}/p3.mp4")

# --- 4. the result, measured
end = res.get("target_end_world")
card(f"{T}/p4.mp4", 4.5, [
    (f"Lifted {res['lifted_m'] * 100:.1f} cm" + (f", ended at z {end[2]:.3f} m" if end else ""), F, 46, "white", -90),
    ("C-RADIO (language grounding)  -  GraspGenX (grasps)  -  cuRobo (motion)  -  Isaac Sim 5.1", FR, 32, "gray", 0),
    (("Over ROS 2 (rmw_zenoh_cpp) exactly as on the real robot - there only the zenoh router address changes"
      if ROS else "The same pipeline takes the real robot's ZED frame (tools/aiw_ros_capture.py) and sends the plan "
      "to its arm_r_controller"), FR, 26, "gray", 60),
    ("Isaac Sim in place of the robot; the real-robot run is next", FR, 26, "gray", 105)])
parts.append(f"{T}/p4.mp4")

open(f"{T}/cc.txt", "w").write("".join(f"file '{p}'\n" for p in parts))
ff("-f", "concat", "-safe", "0", "-i", f"{T}/cc.txt", "-c", "copy", OUT)
print(f"[explain] {OUT}")


# --- the YouTube text, every number from the same logs, chapters from the pieces' own lengths
def dur(p):
    return float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", p],
                                capture_output=True, text=True).stdout)


def mmss(x):
    return f"{int(x) // 60}:{int(x) % 60:02d}"


LABEL = {"p0": "The sentence", "p1a": "Head camera frame (ZED Mini)", "p1b": f"C-RADIO finds the '{bin_q}'",
         "p1c": f"C-RADIO finds the '{obj_q}'", "p2": "GraspGenX grasp candidates + cuRobo plan",
         "pros": "The ROS 2 graph", "pm0": "How the Nav2 map was made", "pnav": "Nav2 drives the AI Worker to the desk"}
chap, k = [], 0.0
for p in parts:
    name = os.path.basename(p)[:-4]
    if name in LABEL:
        chap.append((k, LABEL[name]))
    if name == "p3":
        t0 = k
    k += dur(p)
seen = set()
for c, a, b in caps:
    head = c.split("  ", 1)[1].split(" (")[0]
    if head not in seen:
        seen.add(head); chap.append((t0 + a, head))
chap.append((t0 + t, "Result"))
end_txt = (f"ended at z {end[2]:.3f} m" if end else "")
TXT = f"""========================================
YouTube - Title & Description
Video: {TITLE}.mp4 (1920x1080, 30 fps, ~{dur(OUT):.0f} s)
========================================


[ TITLE ]

{TITLE}


[ DESCRIPTION ]

A ROBOTIS AI Worker (FFW-SG2) {"drives to the desk with Nav2 and then is given" if NAV else "standing still is given"} one RGB-D frame from its head
camera and one sentence -- "{SENTENCE}" -- and does the rest with its right arm
and its own RH-P12-RN gripper. No object labels or coordinates are typed in.

The pipeline, in the order it runs (open source, run locally):
{"0. Drive -- the robot starts " + format(nav_m, ".1f") + " m from the desk. Nav2 (ROBOTIS ffw_navigation parameters: a saved map and odometry, NavFn global planner, Regulated Pure Pursuit) takes it there from its two simulated RTX lidars (merged into /scan like the real dual_laser_merger) and odometry; the map is built from the warehouse point cloud, keeping the points at the lidars' height. It stops " + format(nav_err * 100, ".1f") + " cm from the goal, and everything below runs from there." + chr(10) if NAV else ""}1. See -- NVIDIA C-RADIO (CLIP adaptor, as in cuRobo's feature_mapping example) scores every
   image patch against the words. {"The '" + bin_q + "' is named first (p=" + format(bin_p, ".2f") + "), then the" if bin_q else "The"}
   '{obj_q}' standing on the table is found (p={obj_p:.2f}) and grown to its outline from the depth.
2. Grasp candidates -- NVIDIA GraspGenX (GraspMoE: {moe.group(2)} diffusion + {moe.group(3)} box-face grasps) for the
   RH-P12-RN on the seen points only; {kept.group(1)} clear the depth scene (conf {kept.group(2)}-{kept.group(3)}),
   tried highest confidence first.
3. Motion -- NVIDIA cuRobo plans the reach, the straight-in grasp and the lift around the obstacles
   built from the same depth image (chosen grasp conf {chosen.group(1)}).
4. Execute -- {"over ROS 2 exactly as on the real robot: aiw_ros_pose sends the start pose to the four controllers' "
   "FollowJointTrajectory actions, aiw_ros_capture takes one /zed/zed_node frame + /joint_states, aiw_ros_execute "
   "sends the plan to /arm_r_controller/follow_joint_trajectory (rmw_zenoh_cpp, ROS_DOMAIN_ID 30, like ai_worker "
   "v2). Isaac Sim stands behind those topics and actions in place of the robot's bringup." if ROS else
   "the planned joint rows go to the arm's position drives one per step, as the real arm_r_controller "
   "(JointTrajectoryController) would take them."}
Result in simulation: lifted {res['lifted_m'] * 100:.1f} cm{", " + end_txt if end_txt else ""}.{(chr(10) + "Into the bin: carried over it with the object's centre over the bin's centre, lowered until the wrist "
 "would meet the walls (released " + format(low_cm, ".0f") + " cm over the floor), fingers opened, hand back up.") if low else ""}

Setup
- Robot: ROBOTIS AI Worker FFW-SG2, right arm (7 DoF) + RH-P12-RN gripper, ROBOTIS's own drive gains
- Camera: head ZED Mini, 672x376 (the real robot's VGA setting)
- Perception: NVIDIA C-RADIO
- Grasping: NVIDIA GraspGenX
- Motion: NVIDIA cuRobo
- Simulator: NVIDIA Isaac Sim 5.1 (PhysX)
- Middleware: ROS 2 Jazzy, rmw_zenoh_cpp (the robot side: ai_worker ffw_bringup controllers + ZED wrapper)
{"- Navigation: Nav2 (ROS 2 Jazzy) with ROBOTIS ai_worker ffw_navigation parameters, 2 simulated RTX lidars" + chr(10) if NAV else ""}- Hardware: single NVIDIA RTX 5080, Ubuntu 24.04
Simulation only so far; on the real robot only the zenoh router address changes.

References
- C-RADIO: https://github.com/NVlabs/RADIO
- GraspGenX: https://github.com/NVlabs/GraspGen
- cuRobo: https://github.com/NVlabs/curobo
- AI Worker: https://github.com/ROBOTIS-GIT/ai_worker
- rmw_zenoh: https://github.com/ros2/rmw_zenoh
- Isaac Sim: https://github.com/isaac-sim/IsaacSim
{"- Nav2: https://github.com/ros-navigation/navigation2" + chr(10) if NAV else ""}
Chapters
""" + "\n".join(f"{mmss(a)} {h}" for a, h in chap) + """

#ROS2 #robotics #manipulation #AIWorker #ROBOTIS #NVIDIA #IsaacSim #cuRobo #GraspGen #CRADIO #languagegrounding #grasping #simulation
"""


def youtube_safe(txt):
    """YouTube refuses a description with < or > in it; and a pasted description keeps every line break, so the
    source's wrapped lines are joined back into one line per paragraph / list item."""
    txt = txt.replace("->", "\u2192").replace("<-", "\u2190").replace("<", "").replace(">", "")
    out = []
    for line in txt.split("\n"):
        if out and out[-1] and line.strip() and not line.startswith(("-", "#", "=", "[", "Result in", "Into the bin", "Simulation only")) \
                and not re.match(r"^(\d+\.|\d+:\d\d) ", line) and not out[-1].startswith(("=", "[", "Video:")) \
                and not out[-1].endswith(":") and out[-1] != "Chapters":
            out[-1] = out[-1].rstrip() + " " + line.strip()
        else:
            out.append(line)
    return "\n".join(out)


open(os.path.join(OUT_DIR, "youtube_title_description.txt"), "w").write(youtube_safe(TXT))
print(f"[explain] {os.path.join(OUT_DIR, 'youtube_title_description.txt')}")
