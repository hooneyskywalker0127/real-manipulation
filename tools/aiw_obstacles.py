# Real AI Worker: declare the obstacle the way GraspGenX does -- a cuboid in the env yaml's `extra_collision`
# (end2end/scene_builder.py: {type: cuboid, name, dims, pose=[x, y, z, qw, qx, qy, qz]}, like registry.py's
# cuboid_from_extents: the axis-aligned box around the thing) -- instead of voxelising everything the camera saw.
# The target is left out on purpose, upstream too (scene_builder.py: "the gripper has to reach it").
#
# Here the one obstacle that matters for the arm is what the target stands on (the stack under it): the connected
# group of camera points under the target, from the floor to the target's feet. The robot's own points and the
# target's are dropped first, like e2e does (seg.png labels), so only the stack is left.
#
#   python tools/aiw_obstacles.py <capture_dir> <env.yaml>      rewrites env.yaml's extra_collision, prints the box
import json
import os
import sys

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

sys.path.insert(0, os.environ.get("GGX", "/home/sehoon/Projects/GraspGenX"))
from graspgenx.utils.scene_loaders import depth_to_camera_xyz, transform_xyz  # noqa: E402

CELL = 0.02          # m, footprint grid for the connected group
WINDOW = 0.45        # m around the target in x, y: the stack is looked for here
FLOOR_BAND = 0.10    # m above the lowest points counted as floor, not stack
FEET_GAP = 0.005     # m left between the box top and the target's feet


def main():
    cap, env_path = sys.argv[1], sys.argv[2]
    env = yaml.safe_load(open(env_path))
    cx, cy, feet = [float(v) for v in env["object_slot"]["world_position"]]   # target's feet in base_link
    K = np.asarray(json.load(open(os.path.join(cap, "camera_info.json")))["K"], float)
    meta = json.load(open(os.path.join(cap, "meta_data.json")))
    depth = np.load(os.path.join(cap, "depth.npy"))
    seg = np.array(Image.open(os.path.join(cap, "seg.png")))
    valid = depth > 0
    for lid in meta["label_map"].values():          # robot and target pixels, as e2e drops them
        valid &= seg != lid
    xyz = transform_xyz(depth_to_camera_xyz(depth, K).reshape(-1, 3), np.asarray(meta["camera_pose"])).reshape(depth.shape + (3,))[valid]
    # the floor from the points around the target only: far depth noise reaches z -4 m and would drag it down
    around = xyz[(np.abs(xyz[:, 0] - cx) < 2 * WINDOW) & (np.abs(xyz[:, 1] - cy) < 2 * WINDOW) & (xyz[:, 2] > feet - 2.0)]
    floor = float(np.percentile(around[:, 2], 5)) if len(around) else feet
    near = xyz[(np.abs(xyz[:, 0] - cx) < WINDOW) & (np.abs(xyz[:, 1] - cy) < WINDOW)
               & (xyz[:, 2] > floor + FLOOR_BAND) & (xyz[:, 2] < feet + 0.02)]
    if len(near) < 50:
        print("[obstacles] nothing under the target: extra_collision stays empty")
        env["extra_collision"] = []
    else:
        ij = np.floor((near[:, :2] - near[:, :2].min(0)) / CELL).astype(int)
        grid = np.zeros(ij.max(0) + 1, bool); grid[ij[:, 0], ij[:, 1]] = True
        lab, _ = ndimage.label(ndimage.binary_closing(grid, iterations=2))
        under = np.floor((np.array([cx, cy]) - near[:, :2].min(0)) / CELL).astype(int)
        under = np.clip(under, 0, np.array(grid.shape) - 1)
        win = lab[max(under[0] - 3, 0):under[0] + 4, max(under[1] - 3, 0):under[1] + 4]
        ids = win[win > 0]
        if not len(ids):
            sys.exit("[obstacles] no camera points directly under the target")
        keep = lab[ij[:, 0], ij[:, 1]] == np.bincount(ids).argmax()
        p = near[keep]
        lo = np.array([p[:, 0].min(), p[:, 1].min(), p[:, 2].min()]); hi = np.array([p[:, 0].max(), p[:, 1].max(), min(p[:, 2].max(), feet - FEET_GAP)])
        lo[2] = min(lo[2], floor)
        dims = (hi - lo).tolist(); ctr = ((hi + lo) / 2).tolist()
        env["extra_collision"] = [{"type": "cuboid", "name": "support_stack", "dims": [round(float(d), 4) for d in dims],
                                   "pose": [round(float(c), 4) for c in ctr] + [1.0, 0.0, 0.0, 0.0]}]
        print(f"[obstacles] {len(p)} camera points under the target -> cuboid support_stack dims {np.round(dims, 3).tolist()} "
              f"centre {np.round(ctr, 3).tolist()} (x {lo[0]:.2f}..{hi[0]:.2f}, y {lo[1]:.2f}..{hi[1]:.2f}, z {lo[2]:.2f}..{hi[2]:.2f}); "
              f"target feet z {feet:.3f}")
    yaml.safe_dump(env, open(env_path, "w"), sort_keys=False)


if __name__ == "__main__":
    main()
