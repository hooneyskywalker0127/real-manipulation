#!/bin/bash
# AI Worker, standing still: find the object the words name with the head camera, pick it up, and place or carry it
# (TASK). The pick step of tools/fetch_plan.sh; also runs alone, in Isaac Sim or on the real robot.
#   head RGB-D -> C-RADIO (the words find it) -> GraspGenX (grasps for the robot's own RH-P12-RN)
#   -> cuRobo (collision-free approach / grasp / lift for the right arm) -> execute
#
#   RUN=work/aiw/run1 bash tools/aiw_pick_place.sh              Isaac Sim at both ends (capture, play)
#   SOURCE=real RUN=... bash tools/aiw_pick_place.sh            the real robot over ROS 2 Jazzy: one ZED frame +
#                                                               /joint_states (tools/aiw_ros_capture.py), plan here,
#                                                               then the plan to arm_r_controller
#                                                               (tools/aiw_ros_execute.py) -- printed only; SEND=1
#                                                               sends it. ZED_NS=/zed/zed_node (check ros2 topic list);
#                                                               ZED with depth: config/zed_depth.yaml;
#                                                               POSE=1 first moves to the start pose
#                                                               (tools/aiw_ros_pose.py); ROBOT_HOST=<robot ip>
# Uses the GPU (Isaac, C-RADIO, GraspGenX, cuRobo): run only when no other session needs it.
set -euo pipefail
R=${R:-$(cd "$(dirname "$0")/.." && pwd)}
export GGX=${GGX:-/home/sehoon/Projects/GraspGenX}; G1=${G1:-/home/sehoon/Documents/GitHub/g1-factory-tidy}
ISAAC=${ISAAC:-/home/sehoon/miniconda3/envs/env_isaaclab/bin/python}
GG=${GG:-/home/sehoon/miniconda3/envs/graspgenx/bin/python}
RUN=$(realpath -m "${RUN:?set RUN=<output dir>}"); SOURCE=${SOURCE:-isaac}
ZED_NS=${ZED_NS:-/zed/zed_node}; SEND=${SEND:-0}; SLOW=${SLOW:-1}   # SLOW=2: the real arm at half speed
# ROS 2 for the two ends on the real robot: system python3 with /opt/ros/jazzy, in a subshell so the conda pythons
# above keep their own environment (setup.bash reads unset variables, hence +u). The robot's container runs
# rmw_zenoh_cpp on ROS_DOMAIN_ID 30 (ai_worker docker/Dockerfile.arm64:178-179, "since v2.0.0"); this PC joins the
# zenoh router on the robot (start it there: ros2 run rmw_zenoh_cpp rmw_zenohd) at ROBOT_HOST. RMW=rmw_fastrtps_cpp
# for an older, DDS robot.
SIDE=${SIDE:-r}; export SIDE; ARMN=$([ "$SIDE" = l ] && echo left || echo right)   # SIDE=l: the left arm
RMW=${RMW:-rmw_zenoh_cpp}; ROBOT_HOST=${ROBOT_HOST:-}; POSE=${POSE:-0}
ros() { ( set +u; source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=$RMW ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
          [ -n "$ROBOT_HOST" ] && export ZENOH_CONFIG_OVERRIDE="connect/endpoints=[\"tcp/$ROBOT_HOST:7447\"]"
          python3 "$@" ); }
QUERY=${QUERY:-bottle}; ON=${ON:-table}               # 'table' is in find_by_text's own background list
TASK=${TASK:-pick_and_place_back}     # pick_and_place_in_bin: set down in the bin the words BIN name (_drop_in_bin_centred: dropped)
BIN=${BIN:-purple bin}
REACH=${REACH:-1.0}            # m from base_link in xy: right arm 0.72 m from a shoulder ~0.25 m off the base axis
MINPX=${MINPX:-60}             # find_by_text --min-px: a bigger value drops small look-alike patches (a 65 px card at p=1.00 beat the can at p=0.95)
YMAX=${YMAX:-inf}            # find_by_text --y-max: only regions whose centre y (base_link, +y left) is below this; YMAX=-0.05 = the right-hand cans
PAD=${PAD:-10}               # find_by_text --pad-px: grow the words' mask this many pixels (about 1.5 mm each at 0.55 m); the tight mask made the object and the bin read smaller than they are
CAP=$RUN/capture
mkdir -p "$RUN"
say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$RUN/run.log"; }

# 0. once: the cuRobo model of the right arm (cuRobo RobotBuilder, GPU) for the pose the body holds
if [ ! -f "$R/assets/robots/FFW/curobo/ffw_sg2_${ARMN}_arm.yml" ]; then
  say "0. building the cuRobo robot model"
  $GG "$R/tools/build_aiw_curobo.py" 2>&1 | tee -a "$RUN/run.log"
fi
[ -f "$GGX/ext/gripper_descriptions/gripper_descriptions/assets/x_grippers/rh_p12_rn_a/config.json" ] || \
  CUDA_VISIBLE_DEVICES="" $GG "$R/tools/register_rh_p12_rn.py"

# 1. capture
if [ "$SOURCE" = isaac ]; then
  say "1. Isaac capture"
  $ISAAC "$R/tools/aiw_isaac.py" capture "$CAP" 2>&1 | grep -a "\[aiw_isaac\]\|Error\|Traceback" | tee -a "$RUN/run.log"
elif [ "${REUSE_CAP:-0}" = 1 ]; then
  say "1. reusing the capture already in $CAP"
else
  if [ "$POSE" = 1 ]; then say "0b. ROS 2: the pick-place start pose"; ros "$R/tools/aiw_ros_pose.py" --send 2>&1 | tee -a "$RUN/run.log"; fi
  say "1. ROS 2 capture ($ZED_NS)"
  if [ -n "${ROBOT_SSH:-}" ]; then   # take the picture ON the robot (container ai_worker, /workspace/aiw_ros_capture.py) and copy the files:
    # raw RGB + depth through the SSH tunnel's zenoh took 45 s to over 120 s (12/04), a tar of the result is 1 MB
    $ROBOT_SSH "docker exec ai_worker bash -c 'source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=30; rm -rf /tmp/cap; python3 /workspace/aiw_ros_capture.py /tmp/cap --ns $ZED_NS 1>&2 && tar -C /tmp/cap -czf - .'" 2> >(tee -a "$RUN/run.log" >&2) | (mkdir -p "$CAP" && tar -C "$CAP" -xzf -) || true
  else
    ros "$R/tools/aiw_ros_capture.py" "$CAP" --ns "$ZED_NS" 2>&1 | tee -a "$RUN/run.log"
  fi
fi
for f in rgb.png depth.npy camera_info.json joints.json; do [ -f "$CAP/$f" ] || { say "STOP: $CAP/$f missing"; exit 1; }; done

# 2. camera pose + self mask from the URDF at the measured joints (same for the real robot)
CUDA_VISIBLE_DEVICES="" $GG "$R/tools/aiw_prepare_capture.py" "$CAP" | tee -a "$RUN/run.log"

# 2b. the body cuRobo plans around is the body at the shutter: re-carve the fixed joints (lift, head, left arm) at the
#     measured values. Spheres and the collision matrix live in link frames and are kept. Isaac's lift settles 2.5 cm
#     below the scene's -0.20 under gravity; planned with -0.20 the hand went 2.5 cm lower than cuRobo thought.
CUDA_VISIBLE_DEVICES="" $GG "$R/tools/build_aiw_curobo.py" --carve-only --frozen "$CAP/joints.json" | tee -a "$RUN/run.log"

# 3. language grounding
# The bin is named first so its pixels are taken before the object's words look (find_by_text leaves what an earlier
# sentence named alone); both only within the arm's reach of the standing robot.
# The bin is 0.30 m long: grown 0.25 m from the words' centre, not the default 0.12 (find_by_text --grow-radius doc:
# a 0.6 m crate needs 0.5); at 0.12 a third of the bin went to the box.
if [[ "$TASK" == *_in_bin* || -n "${BIN_WALLS:-}" ]]; then   # BIN_WALLS=1: any task also plans around the BIN's walls (BIN_ON: what it stands on)
  BON=${BIN_ON-$ON}                  # BIN_ON= (empty): no --on, the strongest match wins (a crate whose table the camera does not see)
  say "3a. C-RADIO: '$BIN' on the '$BON'"
  $GG "$G1/grasp/find_by_text.py" "$CAP" "$BIN" ${BON:+--on "$BON"} --label obj_bin --reach "$REACH" --grow-radius 0.25 --pad-px "$PAD" --against "$QUERY" 2>&1 \
    | grep -a "^\[text\]\|^FOUND\|^NOT\|Traceback" | tee -a "$RUN/run.log"
  grep -q "^FOUND obj_bin" "$RUN/run.log" || { say "STOP: bin not found"; exit 2; }
fi
AGAINST=(); if [[ "$TASK" == *_in_bin* || -n "${BIN_WALLS:-}" ]]; then AGAINST=(--against "$BIN"); fi
say "3. C-RADIO: '$QUERY' on the '$ON'"
$GG "$G1/grasp/find_by_text.py" "$CAP" "$QUERY" --on "$ON" --reach "$REACH" --min-px "$MINPX" --y-max "$YMAX" --pad-px "$PAD" ${NEAR:+--near "$NEAR"} "${AGAINST[@]}" 2>&1 \
  | grep -a "^\[text\]\|^FOUND\|^NOT\|Traceback" | tee -a "$RUN/run.log"
grep -q "^FOUND obj_lang" "$RUN/run.log" || { say "STOP: not found"; exit 2; }
[ "${FIND_ONLY:-0}" = 1 ] && exit 0     # only where the object is (base_link), no grasps, no plan

# 4. env for e2e: nothing hand-declared -- the desk and everything else come from the depth (observed_scene); the
#    object slot is only where the visual mesh is drawn, at what the camera saw
REPO="$R" CUDA_VISIBLE_DEVICES="" $GG - "$CAP" "$RUN" <<'PY'
import os, sys, numpy as np, trimesh, yaml
sys.path.insert(0, os.environ["GGX"])
from graspgenx.utils.scene_loaders import load_realworld_scene
cap, run = sys.argv[1], sys.argv[2]
pc = np.asarray(load_realworld_scene(cap)["objects"]["obj_lang"]["pc"])
trimesh.PointCloud(pc).convex_hull.export(f"{run}/object_seen.obj")
lo, hi = pc.min(0), pc.max(0)
assets = []
objs = load_realworld_scene(cap)["objects"]
if "obj_bin" in objs:                    # the bin as GraspGenX's tasks read it: id 'bin', pose = its bottom centre on the
    b = np.asarray(objs["obj_bin"]["pc"])  # support, height to the seen rim; collision 'skip' (registry.py:276-280) --
    blo, bhi = b.min(0), b.max(0)          # cuRobo already has the bin from the depth
    if not os.environ.get("BIN_WALLS"): assets.append({"id": "bin", "type": "procedural_bin", "collision": "skip",
                   "params": {"width": float(bhi[0] - blo[0]), "depth": float(bhi[1] - blo[1]),
                              "height": float(bhi[2] - lo[2])},
                   "pose": {"translation": [float((blo[0] + bhi[0]) / 2), float((blo[1] + bhi[1]) / 2), float(lo[2])],
                            "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0]}})
    print(f"[env] bin seen: centre {np.round((blo + bhi) / 2, 3).tolist()}, extent {np.round(bhi - blo, 3).tolist()}")
# the support as upstream declares a table: one cuboid, top at the target's feet, 0.04 m thick; its x, y extent is the
# camera points at that height (percentiles, so a few stray points do not stretch it)
import json
from PIL import Image
from graspgenx.utils.scene_loaders import depth_to_camera_xyz, transform_xyz
meta = json.load(open(f"{cap}/meta_data.json")); seg = np.array(Image.open(f"{cap}/seg.png"))
xyz = transform_xyz(depth_to_camera_xyz(np.load(f"{cap}/depth.npy"), np.asarray(json.load(open(f"{cap}/camera_info.json"))["K"], float)).reshape(-1, 3),
                    np.asarray(meta["camera_pose"])).reshape(seg.shape + (3,))
top = xyz[(seg != meta["label_map"].get("robot", -1)) & (np.abs(xyz[..., 2] - lo[2]) < 0.03) & (xyz[..., 0] > 0.15) & (xyz[..., 0] < 1.3) & (np.abs(xyz[..., 1]) < 0.9)]
extra = []
if len(top) > 500:
    x0, x1 = np.percentile(top[:, 0], [2, 98]); y0, y1 = np.percentile(top[:, 1], [2, 98])
    extra = [{"type": "cuboid", "name": "table", "dims": [round(float(x1 - x0), 3), round(float(y1 - y0), 3), 0.04],
              "pose": [round(float((x0 + x1) / 2), 3), round(float((y0 + y1) / 2), 3), round(float(lo[2] - 0.02), 3), 1.0, 0.0, 0.0, 0.0]}]
    print(f"[env] table cuboid {extra[0]['dims']} at {extra[0]['pose'][:3]}")
# the bin as four open-top walls (upstream leaves a bin out: one cuboid would block the way in). Each wall sits on the
# seen extent's edge, 0.02 m thick inward and WALL_PAD outward, from the table to the seen rim + WALL_PAD, so the planner
# keeps the hand WALL_PAD away from the carton it cannot see through.
if "obj_bin" in objs:
    wp = float(os.environ.get("WALL_PAD", "0.03")); t = 0.02
    z0, z1 = float(lo[2]), float(bhi[2]) + wp
    cx_, cy_ = (blo[0] + bhi[0]) / 2, (blo[1] + bhi[1]) / 2; sx, sy = bhi[0] - blo[0], bhi[1] - blo[1]; th = t + wp
    for nm, c, d in [("bin_wall_far",  (bhi[0] + (wp - t) / 2, cy_), (th, sy + 2 * wp)),
                     ("bin_wall_near", (blo[0] - (wp - t) / 2, cy_), (th, sy + 2 * wp)),
                     ("bin_wall_left", (cx_, bhi[1] + (wp - t) / 2), (sx, th)),
                     ("bin_wall_right", (cx_, blo[1] - (wp - t) / 2), (sx, th))]:
        extra.append({"type": "cuboid", "name": nm, "dims": [round(float(d[0]), 3), round(float(d[1]), 3), round(float(z1 - z0), 3)],
                      "pose": [round(float(c[0]), 3), round(float(c[1]), 3), round(float((z0 + z1) / 2), 3), 1.0, 0.0, 0.0, 0.0]})
    print(f"[env] bin walls x {blo[0]:.2f}..{bhi[0]:.2f} y {blo[1]:.2f}..{bhi[1]:.2f} z {z0:.2f}..{z1:.2f}, pad {wp} m")
if os.environ.get("MAP_POSE"):          # "x y yaw_deg" of base_link in the Nav2 map: the map's desk and walls as obstacles too
    import subprocess
    mb = json.loads(subprocess.run([sys.executable, os.environ["REPO"] + "/tools/aiw_map_boxes.py", *os.environ["MAP_POSE"].split(), str(float(lo[2]))],
                                   capture_output=True, text=True, check=True).stdout.splitlines()[-1])
    extra += mb
    print(f"[env] map obstacles at robot pose {os.environ['MAP_POSE']}: " + ", ".join(f"{b['name']} {b['dims']} at {b['pose'][:3]}" for b in mb if not b['name'].startswith('map_wall')) + f", {sum(b['name'].startswith('map_wall') for b in mb)} wall tiles")
yaml.safe_dump({"name": "aiw_desk_observed", "assets": assets, "extra_collision": extra,
                "object_slot": {"world_position": [float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2), float(lo[2])]},
                "visual": {"show_ground_grid": True, "background_color": [0.95, 0.95, 0.95],
                           "camera": {"eye": [1.6, -1.4, 1.6], "target": [0.5, -0.2, 0.8]}}},
               open(f"{run}/env.yaml", "w"), sort_keys=False)
print(f"[env] object seen: {len(pc)} points, centre {np.round((lo + hi) / 2, 3).tolist()}, extent {np.round(hi - lo, 3).tolist()}")
PY

# 5. grasps + plan (README demo values: 200 grasps, top 80, threshold 0.7, graspmoe; hold_after_close 150 = demo 3)
#    --rank_grasps_by_confidence: e2e's own switch for "cuRobo picks the most reachable, often a lower-conf one"
#    (e2e_grasp_demo.py:283-290). Without it run6 took a shallow pinch (fingertips on the bottle's near face) that
#    squeezed the bottle out and knocked it over.
# On the real arm a plan must pass tools/aiw_check_traj.py before it is sent. A refused plan (or none) is tried again
# with another sampling seed: GraspGenX's candidates differ from seed to seed, and after the arm-side and height
# filters only a few are left (12/07: 3 of 43 with 200 samples; 31 of 237 with 1000). TRIES=1: one attempt only.
if [ "$SOURCE" != isaac ]; then export ARM_SIDE=$SIDE MIN_APPROACH=${MIN_APPROACH:-0.15}; fi   # the real arm: its own side only, full stand-off only
NUM_GRASPS=${NUM_GRASPS:-$([ "$SOURCE" = isaac ] && echo 200 || echo 1000)}; TOPK=${TOPK:-$([ "$SOURCE" = isaac ] && echo 80 || echo 400)}
PLAN_OK=0
for try in $(seq 1 ${TRIES:-$([ "$SOURCE" = isaac ] && echo 1 || echo 3)}); do
  seed=$(( ${SEED:-0} + try - 1 ))
  say "5. GraspGenX + cuRobo (try $try, seed $seed)"
  rm -f "$RUN/trajectory.json"; sed -i '/^\[check\]/d' "$RUN/run.log"
  cd "$GGX"
  PYOPENGL_PLATFORM=egl PYGLET_HEADLESS=true $GG end2end/e2e_grasp_demo.py \
    --robot_config end2end/robots/ffw_sg2_${ARMN}_arm.yaml --env_config "$RUN/env.yaml" --mesh_file "$RUN/object_seen.obj" \
    --capture_dir "$CAP" --capture_object obj_lang --start-joints "$CAP/joints.json" \
    --task $TASK --playback_mode kinematic --no-viser --no-observed-scene \
    --num_grasps $NUM_GRASPS --topk $TOPK --grasp_threshold 0.7 --planner graspmoe --hold_after_close_frames 150 --seed $seed --rank_grasps_by_confidence \
    --export-grasps "$RUN/grasps.json" --export-trajectory "$RUN/trajectory.json" > "$RUN/e2e.log" 2>&1 || true
  cd "$R"
  grep -a "GraspGen returned\|Collision filter\|Horizontal filter\|Arm-side filter\|Square filter\|Height filter\|Gripper-mesh check\|plan_grasp succeeded\|All plan_grasp strategies failed\|segment\|pick_and_carry: \|Trajectory JSON" \
    "$RUN/e2e.log" | sed 's/.*INFO - //' | tee -a "$RUN/run.log"
  [ -f "$RUN/trajectory.json" ] || { say "   no trajectory on this try"; continue; }
  if [ "$SOURCE" = isaac ]; then PLAN_OK=1; break; fi
  CUDA_VISIBLE_DEVICES="" $GG "$R/tools/aiw_check_traj.py" "$RUN" 2>&1 | grep -a "^\[check\]" | tee -a "$RUN/run.log" || true   # a refusal (exit 5) must not end the script here: the next seed is tried
  if grep -q "^\[check\] clear" "$RUN/run.log"; then PLAN_OK=1; break; fi
  say "   the check refused this plan"; rm -f "$RUN/trajectory.json"
done
[ $PLAN_OK = 1 ] || { say "STOP: no plan that passes the check; nothing sent (see $RUN/e2e.log)"; exit 3; }

# 6. execute
if [ "$SOURCE" = isaac ]; then
  say "6. Isaac play"
  $ISAAC "$R/tools/aiw_isaac.py" play "$RUN/trajectory.json" "$RUN" 2>&1 | grep -a "\[aiw_isaac\]\|Error\|Traceback" | tee -a "$RUN/run.log"
else
  say "6. ROS 2 execute: $([ "$SEND" = 1 ] && echo "sending to arm_${SIDE}_controller" || echo "dry run (SEND=1 sends)")"
  ros "$R/tools/aiw_ros_execute.py" "$RUN/trajectory.json" --slow "$SLOW" $([ "$SEND" = 1 ] && echo --send) 2>&1 | tee -a "$RUN/run.log"
fi
