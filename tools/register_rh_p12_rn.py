# Onboard the AI Worker's own right gripper (ROBOTIS RH-P12-RN-A) into GraspGenX, headless, the way
# GraspGenX's "Integrating a New Gripper" wizard saves one (README.md:214-276, scripts/gripper_config_wizard.py).
# Nothing about the gripper is changed: the links, joints, limits and meshes are cut out of ROBOTIS's own
# ffw_sg2_follower.urdf (ai_worker dbeb34b) unmodified.
#
#   graspgenx env:  python tools/register_rh_p12_rn.py      -> <x_grippers>/rh_p12_rn_a/
#
# What each config.json field comes from:
#   world_joint rpy (0 0 pi/2)  the wizard's step 1 (+Z = approach, +X = closing). The base frame approaches along +Z
#                               and closes along Y, the same as robotiq_2f_85, whose gripper.urdf world_joint is this
#                               exact rotation (x_grippers/robotiq_2f_85/gripper.urdf:8-12)
#   open / close                step 2 / step 4 joint states: gripper_r_joint1 0 = open, 1.1 = closed (URDF limit,
#                               ffw_sg2_follower.urdf:1482; the real arm_r_controller drives the same joint)
#   sweep_volume extents/offset step 3: the wizard's own estimate_inner_sweep_volume at the open state, over the two
#                               distal fingers (r2, l2) -- the wizard's text asks for the space between the fingertips
#   extents2/offset2            step 4: the same estimator at the half-open state the wizard displays
#                               (interpolate_joint_states alpha 0.5); the shipped linkage grippers' half boxes sit
#                               deeper than their open boxes (robotiq_2f_85/140, dh_ag95, onrobot_RG2), which a copy
#                               of the open box with x halved (the wizard's starting value) would not
#   type revolute_2f            step 6 choice: every shipped four-bar 2-finger gripper is revolute_2f (robotiq_2f_85,
#                               robotiq_2f_140, dh_ag95, onrobot_RG2); the wizard's count-based default would say
#                               parallel_2f for any one-actuator gripper, robotiq_2f_85 included
#   fingertip, standoff, bbox, links, symmetric   _step_save (gripper_config_wizard.py:1270-1303)
#   coll_mesh.obj               the loader reads it (graspgenx/x_grippers.py:142) and falls back to a 1 cm box when
#                               it is missing, which would make the scene collision filter meaningless; built from the
#                               URDF collision meshes at the open state (as end2end/write_g1_dex3_config.py:136-145)
import json
import os
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
import yourdfpy

GGX = os.environ.get("GGX", "/home/sehoon/Projects/GraspGenX")
sys.path.insert(0, os.path.join(GGX, "scripts"))
sys.path.insert(0, GGX)
from gripper_config_wizard import (compute_gripper_bbox, detect_finger_geoms, estimate_inner_sweep_volume,  # noqa: E402
                                   export_merged_mesh, interpolate_joint_states)
from graspgenx import get_gripper_descriptions_assets  # noqa: E402

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FFW = os.path.join(R, "assets", "robots", "FFW", "ffw_description")
SRC = os.path.join(FFW, "urdf", "ffw_sg2_follower.urdf")
NAME = "rh_p12_rn_a"
BASE = "gripper_r_rh_p12_rn_base"
OPEN, CLOSE = {"gripper_r_joint1": 0.0}, {"gripper_r_joint1": 1.1}


def carve(dest):
    """gripper_r_* subtree of the AI Worker URDF behind a world link, meshes copied next to it."""
    src = ET.parse(SRC).getroot()
    joints = [j for j in src.findall("joint") if j.find("parent").get("link").startswith(BASE[:-4])
              and j.find("child").get("link").startswith(BASE[:-4])]
    keep = {BASE} | {j.find("child").get("link") for j in joints}
    out = ET.Element("robot", {"name": NAME})
    ET.SubElement(out, "link", {"name": "world"})
    wj = ET.SubElement(out, "joint", {"name": "world_joint", "type": "fixed"})
    ET.SubElement(wj, "parent", {"link": "world"}); ET.SubElement(wj, "child", {"link": BASE})
    ET.SubElement(wj, "origin", {"rpy": "0.0 0.0 1.5708", "xyz": "0.0 0.0 0.0"})
    for link in src.findall("link"):
        if link.get("name") in keep:
            for m in link.iter("mesh"):
                rel = m.get("filename").split("package://ffw_description/", 1)[1]      # meshes/common/rh_p12_rn_a/x.stl
                local = os.path.join("meshes", os.path.basename(rel))
                os.makedirs(os.path.join(dest, "meshes"), exist_ok=True)
                shutil.copy2(os.path.join(FFW, rel), os.path.join(dest, local))
                m.set("filename", local)
            out.append(link)
    for j in joints:
        out.append(j)
    ET.ElementTree(out).write(os.path.join(dest, "gripper.urdf"), encoding="utf-8", xml_declaration=True)
    return sorted(keep)


def main():
    dest = os.path.join(get_gripper_descriptions_assets(), NAME)          # already .../x_grippers
    os.makedirs(dest, exist_ok=True)
    carve(dest)
    robot = yourdfpy.URDF.load(os.path.join(dest, "gripper.urdf"), load_meshes=True, build_collision_scene_graph=True,
                               load_collision_meshes=True)
    assert list(robot.actuated_joint_names) == ["gripper_r_joint1"], robot.actuated_joint_names
    # the wizard's box "should tightly wrap the space between the fingertips" (gripper_config_wizard.py:857): of the
    # moving links detect_finger_geoms finds (r1 l1 knuckles, r2 l2 fingers) only the distal fingers bound it
    fingers = [g for g in detect_finger_geoms(robot, OPEN) if g in ("r2.stl", "l2.stl")]
    assert len(fingers) == 2, fingers
    ext, off, axis = estimate_inner_sweep_volume(robot, OPEN, fingers)
    half = interpolate_joint_states(OPEN, CLOSE, 0.5)
    ext2, off2, axis2 = estimate_inner_sweep_volume(robot, half, fingers)
    assert axis == axis2 == 0, f"closing axis {axis}/{axis2}, expected X after world_joint"
    bmin, bmax = compute_gripper_bbox(robot, OPEN)
    config = {
        "open": OPEN, "close": CLOSE, "fingertip": list(off),
        "sweep_volume": {"extents": ext, "offset": off, "extents2": ext2, "offset2": off2},
        "links": list(robot.link_map.keys()), "standoff": [0.0, ext[2] / 2], "symmetric": True,
        "type": "revolute_2f", "bbox": [bmin, bmax], "base_rotation": np.eye(4).tolist(),
    }
    json.dump(config, open(os.path.join(dest, "config.json"), "w"), indent=4)
    export_merged_mesh(robot, OPEN, os.path.join(dest, "vis_mesh.obj"))
    robot.update_cfg(OPEN)
    cs = robot.collision_scene
    pieces = []
    for g in cs.geometry:
        m = cs.geometry[g].copy(); m.apply_transform(cs.graph.get(g)[0]); pieces.append(m)
    trimesh.util.concatenate(pieces).export(os.path.join(dest, "coll_mesh.obj"))
    print(f"[rh_p12_rn] {dest}")
    print(f"  open box  extents {np.round(ext, 4).tolist()} offset {np.round(off, 4).tolist()}")
    print(f"  half box  extents {np.round(ext2, 4).tolist()} offset {np.round(off2, 4).tolist()}")
    print(f"  bbox {np.round(bmin, 4).tolist()} .. {np.round(bmax, 4).tolist()}, fingers {fingers}")


if __name__ == "__main__":
    main()
