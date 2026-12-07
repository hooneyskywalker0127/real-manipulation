# cuRobo robot model for the AI Worker's right arm, built from ROBOTIS's own URDF with cuRobo's own builder
# (curobo/examples/getting_started/build_robot_model.py: RobotBuilder -> fit_collision_spheres ->
# compute_collision_matrix -> save).
#
# The robot does not move its base, lift, head or left arm during the task, so those joints are baked into the URDF
# as fixed joints at the angles they hold (the same reason end2end/build_g1_right_arm.py carves instead of locking
# a whole body: cuRobo only has to see the joints it plans). The angles come from a JSON {joint: value}: in Isaac the
# scene's start pose, on the real robot a /joint_states snapshot -- so the body cuRobo avoids is the body that is there.
#
#   graspgenx env, CPU:  python tools/build_aiw_curobo.py --carve-only          -> assets/robots/FFW/curobo/ffw_sg2_right_arm.urdf
#   graspgenx env, GPU:  python tools/build_aiw_curobo.py [--frozen state.json] -> + ffw_sg2_right_arm.yml
#
# On top of the builder's output (spheres, self-collision ignore), the yml gets the cspace and the gripper locked
# open while planning, as franka.yml does for its fingers (curobo/content/configs/robot/franka.yml: lock_joints) and
# GraspGenX's UR10e builder does for gripper masters (end2end/build_ur10e_gripper.py:330-333). The arm plans with the
# gripper open; the closing and opening are scheduled by the task (end2end/tasks.py), not planned.
import argparse
import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import yaml

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FFW = os.path.join(R, "assets", "robots", "FFW", "ffw_description")
SRC = os.path.join(FFW, "urdf", "ffw_sg2_follower.urdf")
OUT = os.path.join(R, "assets", "robots", "FFW", "curobo")
SIDE = os.environ.get("SIDE", "r")                        # r | l: which arm is planned
NAME = "ffw_sg2_right_arm" if SIDE == "r" else "ffw_sg2_left_arm"
ARM = [f"arm_{SIDE}_joint{i}" for i in range(1, 8)]
GRIP = f"gripper_{SIDE}_joint1"                                   # master; joints 2-4 mimic it (ffw_sg2_follower.urdf:1516-1582)
TOOL = f"gripper_{SIDE}_rh_p12_rn_base"
# the scene's start pose (scenes/warehouse_ffw_sg2_task.usda): ROBOTIS pick-place start pose, cyclo_lab
# ffw_sg2/joint_pos_env_cfg.py:64-67 (arms, head), lift -0.20 (see the scene); every other joint at 0
SCENE_POSE = {"arm_l_joint1": 0.75, "arm_l_joint4": -2.30, "arm_r_joint1": 0.75, "arm_r_joint4": -2.30,
              "head_joint1": 0.549, "lift_joint": -0.20}


def _rot(axis, q):
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def _rpy_to_R(r, p, y):
    return _rot([0, 0, 1], y) @ _rot([0, 1, 0], p) @ _rot([1, 0, 0], r)


def _R_to_rpy(M):
    p = math.asin(-max(-1.0, min(1.0, M[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        return math.atan2(M[2, 1], M[2, 2]), p, math.atan2(M[1, 0], M[0, 0])
    return math.atan2(-M[1, 2], M[1, 1]), p, 0.0


def carve(frozen):
    """Every joint that is not the right arm or the right gripper becomes fixed at its value in `frozen`."""
    tree = ET.parse(SRC); root = tree.getroot()
    keep = set(ARM) | {GRIP, f"gripper_{SIDE}_joint2", f"gripper_{SIDE}_joint3", f"gripper_{SIDE}_joint4"}
    mimic = {j.get("name"): j.find("mimic") for j in root.findall("joint") if j.find("mimic") is not None}
    for j in root.findall("joint"):
        n, t = j.get("name"), j.get("type")
        if n in keep or t == "fixed":
            continue
        m = mimic.get(n)
        q = float(frozen.get(m.get("joint"), 0.0)) * float(m.get("multiplier", 1)) + float(m.get("offset", 0)) \
            if m is not None else float(frozen.get(n, 0.0))
        o = j.find("origin")
        xyz = np.array([float(v) for v in (o.get("xyz") if o is not None else "0 0 0").split()])
        rpy = [float(v) for v in (o.get("rpy") if o is not None else "0 0 0").split()]
        axis = [float(v) for v in j.find("axis").get("xyz").split()] if j.find("axis") is not None else [1, 0, 0]
        Rj = _rpy_to_R(*rpy)
        if t == "prismatic":
            xyz = xyz + Rj @ (np.asarray(axis) * q)
        elif t in ("revolute", "continuous"):
            Rj = Rj @ _rot(axis, q)
        if o is None:
            o = ET.SubElement(j, "origin")
        o.set("xyz", " ".join(f"{v:.9g}" for v in xyz)); o.set("rpy", " ".join(f"{v:.9g}" for v in _R_to_rpy(Rj)))
        j.set("type", "fixed")
        for tag in ("axis", "limit", "mimic", "dynamics"):
            for e in j.findall(tag):
                j.remove(e)
    for tag in ("transmission", "gazebo", "ros2_control"):
        for e in list(root.findall(tag)):
            root.remove(e)
    for mesh in root.iter("mesh"):
        fn = mesh.get("filename")
        if fn.startswith("package://ffw_description/"):
            mesh.set("filename", os.path.join(FFW, fn.split("package://ffw_description/", 1)[1]))
        elif "realsense2_description/" in fn:                # the wrist D405s, file:///root/ros2_ws/... in the URDF
            mesh.set("filename", os.path.join(os.path.dirname(FFW), fn.split("share/", 1)[1]))
    root.set("name", NAME)
    os.makedirs(OUT, exist_ok=True)
    out = os.path.join(OUT, f"{NAME}.urdf")
    tree.write(out, encoding="utf-8", xml_declaration=True)
    return out


def check(urdf, frozen):
    """The carved model must put every link exactly where the full model does at the same joint values."""
    import yourdfpy
    full = yourdfpy.URDF.load(SRC, load_meshes=False, build_collision_scene_graph=False)
    cut = yourdfpy.URDF.load(urdf, load_meshes=False, build_collision_scene_graph=False)
    q = {j: 0.0 for j in full.actuated_joint_names}; q.update({k: v for k, v in frozen.items() if k in q})
    full.update_cfg(q)
    cut.update_cfg({j: q.get(j, 0.0) for j in cut.actuated_joint_names})
    err = max(np.abs(full.get_transform(l, "base_link") - cut.get_transform(l, "base_link")).max() for l in cut.link_map)
    assert list(cut.actuated_joint_names) == ARM + [GRIP], cut.actuated_joint_names
    assert err < 1e-6, err
    print(f"[curobo] carved {urdf}: {len(cut.link_map)} links, planned joints {cut.actuated_joint_names}, "
          f"max link pose error vs full URDF {err:.1e}")


def add_attached(k):
    """A link for what the hand holds, as franka.yml has (extra_links: attached_object on panda_hand, with sphere slots):
    cuRobo's AttachmentManager writes the held object's spheres there (GraspGenX end2end/tasks.py, pick_and_carry)."""
    k["extra_links"] = {"attached_object": {"parent_link_name": TOOL, "link_name": "attached_object", "joint_name": "attach_joint",
                                            "joint_type": "FIXED", "fixed_transform": [0, 0, 0, 1, 0, 0, 0]}}
    k["extra_collision_spheres"] = {"attached_object": 8}
    k["mesh_link_names"] = [l for l in k["mesh_link_names"] if l != "attached_object"]
    k["collision_link_names"] = [l for l in k["collision_link_names"] if l != "attached_object"] + ["attached_object"]
    k["self_collision_buffer"]["attached_object"] = 0.0
    for l in [TOOL, f"arm_{SIDE}_link5", f"arm_{SIDE}_link6", f"arm_{SIDE}_link7", f"end_effector_{SIDE}_link"] + \
             [f"gripper_{SIDE}_rh_p12_rn_{s}" for s in ("r1", "r2", "l1", "l2")]:      # the hand that holds it
        ig = k["self_collision_ignore"].setdefault(l, [])
        if "attached_object" not in ig: ig.append("attached_object")


def build(urdf, frozen):
    from curobo.robot_builder import RobotBuilder
    b = RobotBuilder(urdf_path=urdf, asset_path="", tool_frames=[TOOL])
    # build_robot_model.py's own example clips the base link at its mounting plane (--clip-link panda_link0 z 0.0);
    # base_link here is the mobile base on the floor
    b.fit_collision_spheres(clip_links={"base_link": ("z", 0.0)})
    # cuRobo's builder ignores pairs that collide at the default joint configuration as sphere-fit false positives
    # (builder_robot.py:431, 486-490), but its temp config has no cspace, so "default" is all zeros, not the pose the
    # body holds. At that pose arm_base_link <-> arm_r_link2 spheres overlap by 1.2 mm while the URDF collision meshes
    # are 25.5 mm apart (trimesh); the mirror pair arm_base_link <-> arm_l_link2 is already ignored by the sampling.
    b.compute_collision_matrix(custom_ignore={"arm_base_link": [f"arm_{SIDE}_link2"]})
    yml = os.path.join(OUT, f"{NAME}.yml")
    b.save(b.build(), yml)
    d = yaml.safe_load(open(yml)); k = d["robot_cfg"]["kinematics"] if "robot_cfg" in d else d["kinematics"]
    k["lock_joints"] = {GRIP: 0.0}
    add_attached(k)
    k["cspace"] = {"joint_names": ARM + [GRIP],
                   "default_joint_position": [float(frozen.get(j, 0.0)) for j in ARM] + [0.0],
                   "cspace_distance_weight": [1.0] * 8, "null_space_weight": [1.0] * 8,
                   "max_acceleration": 15.0, "max_jerk": 500.0}          # franka.yml's values
    yaml.safe_dump(d, open(yml, "w"), sort_keys=False, default_flow_style=None)
    print(f"[curobo] {yml}: {b.num_spheres} spheres on {len(b.collision_link_names)} links, "
          f"cspace {k['cspace']['joint_names']}, locked {k['lock_joints']}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frozen", help="JSON {joint: value} the non-planned joints hold (default: the scene's start pose)")
    ap.add_argument("--carve-only", action="store_true", help="CPU only: write and check the URDF, skip sphere fitting")
    ap.add_argument("--add-attached", action="store_true", help="add the attached_object link to the existing yml and stop")
    a = ap.parse_args()
    if a.add_attached:                                    # patch an existing yml (no GPU, no rebuild)
        yml = os.path.join(OUT, f"{NAME}.yml"); d = yaml.safe_load(open(yml))
        add_attached(d["robot_cfg"]["kinematics"] if "robot_cfg" in d else d["kinematics"])
        yaml.safe_dump(d, open(yml, "w"), sort_keys=False, default_flow_style=None); print(f"[curobo] {yml}: attached_object link added"); return
    frozen = dict(SCENE_POSE) if a.frozen is None else json.load(open(a.frozen))
    urdf = carve(frozen)
    check(urdf, frozen)
    json.dump(frozen, open(os.path.join(OUT, "frozen_joints.json"), "w"), indent=1)
    if not a.carve_only:
        build(urdf, frozen)


if __name__ == "__main__":
    main()
