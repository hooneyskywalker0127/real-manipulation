English | [한국어](README.ko.md)

# real-manipulation

A pipeline in which a real [ROBOTIS AI Worker (FFW-SG2)](https://ai.robotis.com/ai_worker/introduction_ai_worker.html) is given object names, drives to the
objects, picks them up and carries them back. It uses no robot training data, only pretrained models.

A scene graph tells the robot where to go and which of the things the camera sees is the object.
Nav2 drives, C-RADIO finds the object in one head-camera image, GraspGenX proposes grasps and
cuRobo plans the arm paths. The same picking code also runs on a digital twin in Isaac Sim.

### ▶ Real-robot demo video (YouTube)

[![Play the real-robot video: fetching two objects and putting them into a box on the desk](docs/thumb_two_in_box.jpg)](https://youtu.be/jHoo7jML0oQ)

Click the image to play it on YouTube — https://youtu.be/jHoo7jML0oQ

The robot picks the water bottle with the right hand and the yellow-lidded container (named `리챔`
in the scene graph) with the left, carries both back and puts them into a box on the desk one at a
time. There is no teleoperation from the first drive to the end. This is one run on the real robot,
not a measured success rate. The video of bringing both back and holding them out is at
https://youtu.be/gk8a6tefPtQ.

The English sentence on the first screen of the videos is a caption. The runs in the videos were
not started from a sentence; they were started by typing a command with the object names and the
arm for each (`fetch_two.sh "Water Bottle:r" "리챔:l"`). `tools/sentence_to_cmd.py`, which turns a
sentence into this command, was added afterwards (12/15) and has not been run on the real robot.

All videos: https://www.youtube.com/playlist?list=PLVqA_-hWVQS8

## Environment

Everything was run with the combination below. Computation is on a PC, which talks to the robot
over ROS 2. Two conda environments are used. On the Isaac Sim side a version mismatch with Isaac
Lab breaks at the API level, so use these versions as they are.

| | `graspgenx` (C-RADIO, GraspGenX, cuRobo) | `env_isaaclab` (Isaac Sim, simulation only) |
|---|---|---|
| Python | 3.11.16 | 3.11.15 |
| PyTorch | 2.8.0+cu128 | 2.7.0+cu128 |
| cuRobo | `nvidia-curobo` (NVlabs/curobo `8e734f3`, editable) | — |
| GraspGenX | NVlabs/GraspGenX `5d459e6` + local changes | — |
| Isaac Sim / Isaac Lab | — | 5.1.0 (pip) / 2.3.2 (tag `v2.3.2`, commit `37ddf62`) |

Other conditions:

- ROS 2 Jazzy (system python3), middleware `rmw_zenoh_cpp`, `ROS_DOMAIN_ID=30`. The robot's
  container uses these settings, so the PC matches them.
- The GPU was an RTX 5080 (16 GB).
- The robot is a ROBOTIS AI Worker FFW-SG2: swerve base, two 7-axis arms with RH-P12-RN
  grippers, a ZED Mini on the head (672x376) and two 2D lidars. On the robot, Nav2
  (`nav2_bringup`) and the ROBOTIS `ai_worker` bringup are running.

## What is not in this repository

Paths inside the repository are resolved from the repository root. The items below live outside
it because of size or ownership, and are pointed to by environment variables at the top of the
scripts.

| Variable | Points to | Note |
|---|---|---|
| `GGX` | the `GraspGenX` clone | holds the checkpoints and the gripper description |
| `ISAAC` / `GG` | the `python` of each conda environment | default `~/miniconda3/envs/<env>/bin/python` |
| `ROBOT_SSH` | the ssh command that enters the robot | used to run the capture and Nav2 commands on the robot |

What is missing and why:

- **Local changes in the GraspGenX clone.** The grasp filtering rules (`ARM_SIDE`, `SQUARE_DEG`,
  `VERT_DEG`, `HORIZ_DEG`, `GRASP_Z_FRAC`), the lift-and-fold task (`pick_and_carry`) and the
  left/right arm profiles for the FFW-SG2 are in `end2end/` of the `GGX` clone. This repository
  alone does not reproduce the runs.
- **Site data.** The lab map (`maps/`) and the scene graph (`scene_graph_*/`) belong to the site
  and to other people's work, so they are not uploaded. The map is in Nav2 format (pgm + yaml) and
  the scene graph is Hydra (Spark DSG) JSON.
- **Robot assets.** `assets/robots/FFW` (USD and URDF from ROBOTIS `cyclo_lab` and `ai_worker`)
  and the NVIDIA props come from their own repositories. The cuRobo robot model is built from the
  URDF by `tools/build_aiw_curobo.py`.
- **Run results and site notes.** `work/`, `logs/` and notes with access details stay local.

The C-RADIO v3-B weights are read from `~/.cache/torch/hub`.

## Layout

```
tools/            all run scripts; an index by purpose is in tools/README.md
  fetch_two.sh        fetch two objects (both arms)
  put_in_box.sh       put the held objects into the box
  put_in_box_sweep.sh recompute, from a saved run, whether a plan exists at each distance to the box
  fetch_plan.sh       fetch one object: drive, correct, pick, return
  fetch_nav.py        robot side: scene-graph lookup, choice of stand, Nav2 drive
  aiw_pick_place.sh   picking step: C-RADIO → GraspGenX → cuRobo → check → execute
  aiw_check_traj.py   check before sending to the arm
config/
  aiw_nav/            real-robot Nav2 settings, per-object settings (grasp_spot_<name>.json), zenoh client config
  nav2/               simulation Nav2 settings
  zed_depth.yaml      turns ZED depth on
scenes/           Isaac Sim scenes (.usda)
robot_patches/    changes applied to the ai_worker repository on the robot (diff)
robot_side/       one-off scripts and settings that existed only on the robot (as copied before it was returned)
docs/             run modes, Nav2 interface, URDF and topic comparison, README images
```

`tools/README.md` and the files under `docs/` are in Korean.

## Fetching by object name (tools/fetch_plan.sh)

[![Fetching the water bottle](docs/thumb_fetch_bottle.jpg)](https://youtu.be/0eeiLsDzENs)

Above is the water bottle. The yellow-lidded container is at https://youtu.be/nExbMkrfxDs and the
Pringles can at https://youtu.be/nYo3qe6RIO0.

```
object name ("Water Bottle", as written in the scene graph)
  → scene graph   finds the map coordinates by the object name (Hydra DSG, 14 objects on the desk)
  → stand         of 36 directions around the object, the one where the robot body touches no
                  obstacle cell and the path is shortest
  → Nav2          drives there (0.2 m/s)
  → camera        takes the C-RADIO region closest to the scene-graph position as the object, then
    correction    turns and approaches in place to bring the object to a fixed spot in front of the arm
  → GraspGenX     proposes grasps from the visible points and filters them by rules
  → cuRobo        plans approach, grasp, lift and folding the arm while holding
  → check         only plans that pass are sent to the arm
  → Nav2          carries the object back to the start and holds the arm out
```

```bash
bash tools/fetch_plan.sh "Water Bottle"                       # prints the stand and path only, moves nothing
GO=1 bash tools/fetch_plan.sh "Water Bottle"                  # drive + plan only (the arm does not move)
HOME_POSE="x y yaw" MINPX=1000 GO=1 SEND=1 HORIZ_DEG= SLOW=3 \
  ROBOT_SSH="ssh -p 2222 robotis@localhost" \
  bash tools/fetch_plan.sh "Water Bottle"                     # actually picks it and brings it back
bash tools/fetch_watch.sh <output file>                       # show only the steps and the failure lines
```

The arm does not move until `SEND=1` is given. For safety the arm was run at 1/3 of the planned
speed (`SLOW=3`). Run with a hand on the emergency stop. Do not edit these scripts during a run
(bash reads the file while executing it).

Main environment variables:

| Variable | Default | Meaning |
|---|---|---|
| `GO` / `SEND` | `0` / `0` | the base drives only with `GO=1`, the arm moves only with `SEND=1` |
| `SIDE` | `r` | arm to use (`r` or `l`) |
| `HOME_POSE` | (script default) | map coordinates of the place to return to, `x y yaw(deg)` |
| `SLOW` | `2` | how many times slower the arm moves. The real runs used `3` for safety |
| `STAND` | `auto` | `saved` uses the stand stored in the object's settings file |
| `MINPX` | `60` | minimum pixels of a C-RADIO region. `1000` on the real robot |
| `PRESENT` | `1` | hold the arm out after returning |
| `TRIES` | `5` | how many times to retry with another set of candidates when there is no plan or the check rejects it. If all fail, the robot moves to another stand |
| `BOX` | (unset) | `1` in `fetch_two.sh`: after returning, put the objects into the box in front instead of holding them out |
| `INIT_MIN_SCORE` | `0.75` | minimum score of the lidar-to-map match at departure |

Per-object settings are in `config/aiw_nav/grasp_spot_<name>.json`.

| Key | Example | Meaning |
|---|---|---|
| `english_query` | `water bottle` | the words C-RADIO looks for |
| `horiz_deg` | `45` | side grasps only (within this angle of horizontal) |
| `square_deg` | `10` | only grasps whose approach and fingers are level and that centre the object between the fingers |
| `grasp_z_frac` | `0.30,0.65` | only grasps whose fingertips fall in this fraction of the object's height (the body of a bottle, not its neck) |
| `vert_deg` | `45` | top-down grasps only (low containers) |
| `return_via` | `[x, y, yaw]` | a place to pass through first on the way back |

### Check before sending to the arm (tools/aiw_check_traj.py)

The joint path planned by cuRobo is followed again and the following are checked. If any one
fails, the path is not sent.

- No point of the arm enters an obstacle box. The boxes are the desk top seen by the camera, and
  the desk, rack, walls and the keep-out zone behind the robot taken from the Nav2 map
  (`tools/aiw_map_boxes.py`).
- No joint bends close to its limit.
- On the way to the grasp, the hand does not pass within 4 cm of the object.
- After the lift, the held object does not come within 2 cm of the desk top.

The folding path is planned with the held object attached to the robot (cuRobo
`AttachmentManager`). If the gripper closes all the way to the commanded value, the hand is taken
to be empty and the arm backs out along the path it came in on.

## Fetching two objects (tools/fetch_two.sh)

[![Fetching two objects](docs/thumb_two_objects.jpg)](https://youtu.be/gk8a6tefPtQ)

`fetch_plan.sh` is run twice in a row with an arm assigned to each object. After picking the first
object the robot goes to the second while holding it, picks the second with the other arm, and
returns with one in each hand and holds both arms out.

```bash
HOME_POSE="x y yaw" MINPX=1000 GO=1 SEND=1 HORIZ_DEG= SLOW=3 \
  ROBOT_SSH="ssh -p 2222 robotis@localhost" \
  bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"
```

The run in the video took 10 min 54 s from the first wheel command to the end. If the first object
cannot be picked the robot returns as it is; if the second cannot be picked it returns with the
first only.

### Sentence to command (tools/sentence_to_cmd.py)

Takes a sentence and prints the one-line run command above. It runs nothing. A local LLM only picks
the objects the sentence names from the 14 names in the scene graph and decides where the sentence
says to put them (with the person / in the box / anything else). The object named first is given
to the right arm, and the stand in front of the box is the coordinates in `BOX_POSE`. The model's
answer is not trusted as it is: the tool stops if an object is not in the scene graph, if there are
not one or two objects, or if the task is neither fetching nor putting into the box.

```bash
python tools/sentence_to_cmd.py "Bring me the water bottle and the yellow-lidded container, and put them in the box."
# BOX=1 HOME_POSE="-0.32 -2.55 174" bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"
MODEL=kakaocorp/kanana-1.5-2.1b-instruct-2505 python tools/sentence_to_cmd.py "..."   # another model (default: google/gemma-3-4b-it)
python tools/sentence_to_cmd.py --check     # whether 10 sentences give the commands set for them
python tools/sentence_to_cmd.py --heldout   # the 20 sentences of the table below
```

It was added on 2026-12-15. The real runs of 12/04–12/08 were started by typing the command
without this conversion, and nothing has been run on the real robot starting from a sentence. For
the sentence above it prints the same command that was typed on 12/08.

The table is the result of running 20 sentences, newly written after the prompt was final (12 that
must run, 8 that must stop), once per model. The sentences were written by the author, who knows
the objects on the desk (17 English, 3 Korean), and are in `HELDOUT` of `tools/sentence_to_cmd.py`.

| Model | Correct | Wrong command |
|---|---|---|
| Gemma 3 4B (Google) | 20 / 20 | 0 |
| Kanana 1.5 2.1B (Kakao) | 18 / 20 | 2 |

Kanana's two are one where it chose a different object and one where it read "Open the
three-drawer organizer" as a fetch.

### Fetching and putting into a box (tools/put_in_box.sh)

[![Fetching two objects and putting them into a box](docs/thumb_two_in_box.jpg)](https://youtu.be/jHoo7jML0oQ)

With `BOX=1` the robot, after returning with the two objects, puts them one at a time into a box
on the desk instead of holding them out. `HOME_POSE` is a place facing the box about 0.8 m away.

```bash
BOX=1 HOME_POSE="x y yaw" MINPX=1000 GO=1 SEND=1 HORIZ_DEG= SLOW=3 \
  ROBOT_SSH="ssh -p 2222 robotis@localhost" \
  bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"
```

```
arrival in front of the box
  → camera     C-RADIO finds 'cardboard box'; the robot turns and approaches until the front of the box is 0.62 m ahead
  → cuRobo     with the four walls of the box and the desk under it as obstacles, a path to above the box with the held object attached to the hand
  → check      the arm touches no box, the held object passes above the wall, and the release point is inside the box
  → execute    move above the box, open the gripper, fold the arm back along the same path (one arm at a time)
```

It was run once on the real robot on 2026-12-08. The objects are released about 0.23 m above the
bottom of the box and dropped.

#### Distance to the box and the arm path (tools/put_in_box_sweep.sh)

Whether a path would have been found had the robot stood closer to or farther from the box,
recomputed from the images and joint values saved in that run. The robot is not used, and each
condition was planned once. ○ means a path was found and passed the pre-send check, × means no
path. "Free" is the current method, which does not fix the hand orientation; "fixed" tries only
the orientation the hand had when it grasped (rotation about the vertical axis only).

| Left arm (container grasped from above), to the near wall | 0.51 m | 0.56 m | 0.61 m | 0.66 m | 0.71 m | 0.76 m |
|---|---|---|---|---|---|---|
| Free | ○ | ○ | ○ | ○ | × | × |
| Fixed | ○ | ○ | × | × | × | × |

| Right arm (water bottle grasped from the side), to the near wall | 0.47 m | 0.52 m | 0.57 m | 0.62 m | 0.67 m | 0.72 m |
|---|---|---|---|---|---|---|
| Free | ○ | ○ | ○ | ○ | ○ | × |
| Fixed | ○ | ○ | ○ | ○ | ○ | × |

In the actual run the near wall was at 0.61 m for the left arm and 0.57 m for the right. With the
hand orientation fixed, the left arm would have had no path at that distance.

```bash
MAP_POSE="x y yaw" bash tools/put_in_box_sweep.sh work/aiw/<run>_2/box "l:work/aiw/<run>_2" "r:work/aiw/<run>_1"
```

### Known limits

- Each video is one run on the real robot. No success rate was measured.
- Nav2 stops within about 0.2 m of the goal. Bringing the object in front of the arm is done by
  the camera correction. The robot does not reverse, so if it stands too close from the start it
  plans at that distance.
- A held object is modelled as one column from the fingertips to the desk top. The object held by
  the other arm is not in the robot model. In the 12/08 run the left arm touched the water bottle
  in the right hand while picking the container (it was not dropped).
- Whether an arm path is found depends on the stand and on the object region the camera captures.
  If no path is found at one stand, the robot moves to another place around the object and tries
  again (up to 3 places). It does not compute in advance which stand will work.
- Holding the arm out after returning is one fixed joint pose, not a cuRobo plan.
- Things the 2D lidars and the head camera cannot see (such as the handle of a transparent safety
  door) have to be painted into the map by hand.
- The lift is not lowered below -0.23 m. The gripper touches the body.

## Pick and place in place (tools/aiw_pick_place.sh)

[![Picking a Pringles can and putting it into a box](docs/youtube_thumb.jpg)](https://youtu.be/BpTbZfzxGVI)

This is the picking step of the fetch, and it also runs on its own. The robot stands still and,
from one head-camera image and the English name of the object, picks the object and puts it back
in place or into a box. With only the two ends swapped, the same code runs in Isaac Sim and on the
real robot.

```bash
RUN=work/aiw/run1 bash tools/aiw_pick_place.sh              # capture and replay in Isaac Sim
SOURCE=real RUN=work/aiw/real1 ROBOT_HOST=<robot IP> bash tools/aiw_pick_place.sh
                                                            # real robot: one capture + plan only
SOURCE=real RUN=work/aiw/real1 ROBOT_HOST=<robot IP> POSE=1 SEND=1 SLOW=2 \
  bash tools/aiw_pick_place.sh                              # real robot: actually moves
```

| Variable | Default | Meaning |
|---|---|---|
| `RUN` | required | result folder of this run. Use a new name each time |
| `SOURCE` | `isaac` | `real` captures from the real robot over ROS 2 |
| `QUERY` / `ON` | `bottle` / `table` | the words for the object to pick, and the surface it stands on |
| `TASK` | `pick_and_place_back` | `pick_and_place_in_bin` places into the bin of `BIN`; `pick_and_carry` lifts and folds |
| `BIN` | `purple bin` | the words for the bin (box) to place into |
| `SIDE` | `r` | arm to use |
| `ROBOT_HOST` / `ROBOT_SSH` | (unset) | address of the robot's zenoh router / ssh command for capturing on the robot |
| `POSE` | `0` | `1` moves to the start pose first |
| `SEND` / `SLOW` | `0` / `1` | the arm moves only with `SEND=1`. `SLOW=2` is half speed |
| `REUSE_CAP` | `0` | `1` replans only, from the saved image in `RUN/capture` |
| `BIN_WALLS` / `WALL_PAD` | (unset) / `0.03` | treat the walls of the bin as obstacles, and the margin (m) by which they are inflated |

Because planning can be rerun from a saved capture (`REUSE_CAP=1 SEND=0`), a change to the rules
or the check is first tried on past scenes before it goes to the real robot.

In the real-robot video that puts the can into a box, the can is released about 26 cm above the
bottom of the box and dropped. Setting it down would need more clearance between the hand and the
box walls than the planner found.

## Isaac Sim digital twin and Nav2

[![Driving to the desk with Nav2 in Isaac Sim and putting a bottle into a bin](docs/thumb_sim_nav.jpg)](https://youtu.be/OK5_418ku9w)

The AI Worker in Isaac Sim is made to expose the same ROS 2 interface as the real robot (TF,
`/scan`, `/odom`, arm actions), so Nav2 and the picking code are used unchanged. The specification
is in `docs/nav2_interface.md` and the design in `docs/isaac_nav2_design.md`.

```bash
python tools/check_scene.py                                    # CPU check of the scene
python tools/open_scene.py scenes/warehouse_ffw_sg2.usda       # open in Isaac Sim
python tools/make_nav2_map.py                                  # build a Nav2 map from the scan point cloud (maps/nav2)
ros2 launch tools/aiw_nav2.launch.py map:=maps/nav2/map.yaml   # Nav2 (AMCL + navigation)
RUN=work/aiw/ros_bottle bash tools/aiw_sim_ros_run.sh          # Isaac stands in for the robot behind ROS 2
NAV=1 RUN=work/aiw/ros_bottle bash tools/aiw_sim_ros_run.sh    # drive to the desk with Nav2, then pick
```

In simulation four cases were each run once: a bottle and a box, each put back in place and put
into a bin. The other three videos: [box into the bin](https://youtu.be/0tMtr05Jo60),
[bottle back in place](https://youtu.be/qBE8NtgHh28), [box back in place](https://youtu.be/J8ddGdALAaA).

The scene is a warehouse scanned with Matterport and reworked into a map for Isaac Sim
(`tools/make_isaac_map.py`). There is also a variant that uses a Gaussian-splat view with a hidden
collision mesh (`scenes/warehouse_ffw_sg2_splat.usda`). The original scan and the large USD files
are not in the repository.

## Connecting to the real robot

The two ways it runs on the real robot (computing on the PC and controlling over the network /
running everything on the robot's Jetson) are described in `docs/run_modes.md`. All real runs so
far used the first.

```bash
bash tools/aiw_check_pc.sh                          # check that the PC is ready (without the robot)
ROBOT_HOST=<robot IP> bash tools/aiw_check_link.sh  # from the PC: connection, topics, actions, ZED depth
```

The check scripts only print OK / MISSING and move nothing.

Things to know on the robot side:

- If the PC is on a different network from the robot, it connects through a reverse tunnel, and
  ROS on the PC must be in zenoh client mode for the topics to appear
  (`config/aiw_nav/zenoh_pc_client.json5`).
- Receiving raw head-camera images through the tunnel is slow, so captures are taken on the robot
  and only the files are fetched.
- Nav2 must be started directly with `localization_launch.py` and `navigation_launch.py` of
  `nav2_bringup` for `config/aiw_nav/navigation_zed_layer.yaml` to take effect. The robot shape is
  a rectangular footprint (front 0.22, rear 0.40, sides 0.30 m).
- The changes that stop the ZED from publishing its own `map→odom` and connect the ZED frames to
  the head are in `robot_patches/ai_worker/`.
- Before and after driving, one lidar scan is matched to the map and the actual position is set
  again (`tools/aiw_grab_scan.py`, `tools/aiw_lidar_match.py`).

## SLAM, driving and teleoperation

[![Building a SLAM map with two lidars and driving with Nav2](docs/thumb_slam_nav2.jpg)](https://youtu.be/JKxHHrpnP1w)

A video of building a SLAM Toolbox map with the real robot and driving on it with Nav2.
`bash tools/aiw_rviz.sh map` (or `nav`) starts RViz on this PC.

A teleoperation video, driving the SG2 with the LG2 leader arms, is at
https://youtu.be/KS2cN4Fi4do. It was recorded with ROBOTIS Cyclo Intelligence, and the step of
training a policy on the collected data is still being prepared (`tools/smolvla_train.sh`).

## Making the videos

During a run a bag is recorded on the robot (head camera, TF, lidar, path, costmap, joints), and
afterwards it is combined with the run log into an explained video. Every number on screen is read
from the log of that run. The top-down view in the driving scenes is not an RViz recording; it is
drawn afterwards from the recorded topics.

```bash
python3 tools/aiw_fetch_video.py  RUN_DIR FRONT_VIDEO OUT_DIR TITLE     # one object
python3 tools/aiw_fetch2_video.py PREFIX  FRONT_VIDEO OUT_DIR TITLE     # two objects (the two runs PREFIX_1, PREFIX_2)
python3 tools/aiw_fetch2box_video.py PREFIX FRONT_VIDEO OUT_DIR TITLE   # two objects + into the box (including runs that retried from another stand)
python tools/aiw_explain_video.py RUN_DIR "sentence" OUT_DIR TITLE      # pick and place in place
```

## Documents

| File | Contents |
|---|---|
| `tools/README.md` | script index (by purpose) |
| `docs/run_modes.md` | the two ways it runs on the real robot, and the network |
| `docs/aiw_restore.md` | when the robot is borrowed again: robot-side setup (`tools/aiw_robot_setup.sh`), start order, last run, known problems |
| `docs/nav2_interface.md`, `docs/isaac_nav2_design.md` | Nav2 interface and the Isaac design |
| `docs/robot_urdf_topics.md` | comparison of the URDF with `/joint_states`, TF, controllers and sensor frames |

## References

- Hydra: https://github.com/MIT-SPARK/Hydra
- Nav2: https://github.com/ros-navigation/navigation2
- C-RADIO: https://github.com/NVlabs/RADIO
- GraspGenX: https://github.com/NVlabs/GraspGenX
- cuRobo: https://github.com/NVlabs/curobo
- Gemma 3: https://huggingface.co/google/gemma-3-4b-it (used by `tools/sentence_to_cmd.py` to turn a sentence into the command)
- AI Worker: https://github.com/ROBOTIS-GIT/ai_worker
