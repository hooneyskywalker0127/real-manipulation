# Turn one head-camera frame of the AI Worker into the capture GraspGenX reads
# (graspgenx/utils/scene_loaders.py load_realworld_scene: meta_data.json, depth.npy, rgb.png, seg.png).
# The same step for Isaac and for the real robot: both only hand over what the real robot has --
#   rgb.png             the ZED Mini left rectified image (672x376)
#   depth.npy           metres along the optical axis, 0 = no depth, same pixels as rgb
#   camera_info.json    {"K": 3x3}  (real: the ZED's camera_info; Isaac: from the camera's aperture)
#   joints.json         {joint: value} at the shutter (real: /joint_states; Isaac: the articulation)
# and everything else is computed here from ROBOTIS's URDF:
#   camera_pose         base_link -> zed_left_camera_optical_frame by FK at those joints (OpenCV optical frame,
#                       which is the convention depth_to_camera_xyz unprojects in). The capture is written in
#                       base_link, z up, floor at 0: the frame the robot knows and plans in, on the real robot too.
#   seg.png "robot"     pixels whose point lies within SELF_TOL of the robot's own collision meshes at those joints.
#                       The head camera sees the raised arms; left in, they become an obstacle shaped like the
#                       robot and every plan starts in collision (e2e_grasp_demo.py:2021-2047 drops the "robot"
#                       label for exactly this). Done from the URDF, not from a simulator label, so the real robot
#                       gets the same mask.
#
#   graspgenx env (CPU):  python tools/aiw_prepare_capture.py <capture_dir>
import json
import os
import sys

import numpy as np
import trimesh
import yourdfpy
from PIL import Image
from scipy.spatial import cKDTree

sys.path.insert(0, os.environ.get("GGX", "/home/sehoon/Projects/GraspGenX"))
from graspgenx.utils.scene_loaders import depth_to_camera_xyz, transform_xyz  # noqa: E402

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.join(R, "assets", "robots", "FFW", "ffw_description", "urdf", "ffw_sg2_follower.urdf")
CAM = "zed_left_camera_optical_frame"
# 2 cm: twice the ZED Mini's depth noise at 1 m (Stereolabs spec ~1%), so the arm's own surface is caught and an
# object resting against it is not.
SELF_TOL = 0.02
ROBOT_ID = 1


def load_robot():
    mesh_dir = os.path.dirname(os.path.dirname(URDF))
    return yourdfpy.URDF.load(URDF, build_scene_graph=True, load_meshes=False, build_collision_scene_graph=True,
                              load_collision_meshes=True,
                              filename_handler=lambda fname: os.path.join(os.path.dirname(mesh_dir), fname.split("share/", 1)[1])
                              if "realsense2_description/" in fname else
                              os.path.join(mesh_dir, fname.split("package://ffw_description/", 1)[-1]))


def robot_surface(robot, q, n_per_m2=40000):
    """Points on the robot's collision meshes at joint state q, in base_link."""
    robot.update_cfg({j: float(q.get(j, 0.0)) for j in robot.actuated_joint_names})
    cs = robot.collision_scene
    pts = []
    for g in cs.geometry:
        m = cs.geometry[g].copy(); m.apply_transform(cs.graph.get(g)[0])
        n = max(200, int(m.area * n_per_m2))
        pts.append(trimesh.sample.sample_surface(m, n, seed=0)[0])
    return np.concatenate(pts)


def main():
    cap = sys.argv[1]
    K = np.asarray(json.load(open(os.path.join(cap, "camera_info.json")))["K"], float)
    q = json.load(open(os.path.join(cap, "joints.json")))
    depth = np.load(os.path.join(cap, "depth.npy")).astype(np.float32)
    depth[~np.isfinite(depth)] = 0.0
    np.save(os.path.join(cap, "depth.npy"), depth)
    robot = load_robot()
    robot.update_cfg({j: float(q.get(j, 0.0)) for j in robot.actuated_joint_names})
    cam_pose = robot.get_transform(CAM, "base_link")
    valid = depth > 0
    xyz = transform_xyz(depth_to_camera_xyz(depth, K).reshape(-1, 3), cam_pose).reshape(depth.shape + (3,))
    d, _ = cKDTree(robot_surface(robot, q)).query(xyz[valid], distance_upper_bound=SELF_TOL)
    seg = np.zeros(depth.shape, np.uint8)
    seg[np.where(valid)[0][np.isfinite(d)], np.where(valid)[1][np.isfinite(d)]] = ROBOT_ID
    Image.fromarray(seg).save(os.path.join(cap, "seg.png"))
    json.dump({"intrinsics": K.tolist(), "camera_pose": cam_pose.tolist(), "label_map": {"robot": ROBOT_ID},
               "frame": "base_link (z up, floor 0)", "camera_frame": CAM}, open(os.path.join(cap, "meta_data.json"), "w"),
              indent=1)
    z = xyz[valid][:, 2]
    print(f"[prepare] {cap}: {int(valid.sum())} depth px, robot {int((seg == ROBOT_ID).sum())} px, "
          f"camera at {np.round(cam_pose[:3, 3], 3).tolist()} in base_link, depth z {z.min():.2f}..{z.max():.2f} m")


if __name__ == "__main__":
    main()
