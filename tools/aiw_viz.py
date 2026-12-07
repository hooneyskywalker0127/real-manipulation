#!/usr/bin/env python3
"""Live viser view of one aiw_pick_place run: camera cloud, object, grasps, robot + collision spheres.

  python tools/aiw_viz.py <RUN dir> [--port 8080]

The page fills in as files appear in the run dir (capture/, grasps.json, trajectory.json, e2e.log), so it
can be opened before the pipeline starts. Everything is in the robot base frame (z up).
  - grey/colour points: camera scene (robot pixels dropped); red: the object
  - lines: grasps coloured by confidence; the slider picks one
  - robot meshes at the trajectory frame of the slider (capture joints when there is no trajectory yet)
  - spheres: cuRobo collision spheres; green = clear of the scene points by more than the margin, red = closer
Run it with the GraspGenX python (viser, yourdfpy, trimesh, scipy).
"""
import argparse, json, os, sys, time
from pathlib import Path

import numpy as np
import viser
import yaml
from PIL import Image
from scipy.spatial import cKDTree

GGX = os.environ.get("GGX", "/home/sehoon/Projects/GraspGenX")
ROBOT_YML = Path(__file__).resolve().parent.parent / "assets/robots/FFW/curobo/ffw_sg2_right_arm.yml"
sys.path[:0] = [GGX, GGX + "/end2end"]
from trajectory_visualizer import URDFFK  # noqa: E402


def load_capture(d):
    meta = json.loads((d / "meta_data.json").read_text())
    K = np.array(meta["intrinsics"]); T = np.array(meta["camera_pose"])
    dep = np.load(d / "depth.npy"); seg = np.array(Image.open(d / "seg.png"))
    rgb = np.array(Image.open(d / "rgb.png").convert("RGB"))
    v, u = np.nonzero((dep > 0) & np.isfinite(dep))
    z = dep[v, u]
    p = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z, np.ones_like(z)])
    pts = (T @ p)[:3].T
    lab = seg[v, u]; lm = meta["label_map"]
    obj = [k for k in lm if k != "robot"]
    is_obj = np.isin(lab, [lm[k] for k in obj])
    keep = lab != lm.get("robot", -1)
    return pts, rgb[v, u], is_obj, keep, T[:3, 3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run"); ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--margin", type=float, default=0.02, help="sphere turns red closer than this to a scene point (m)")
    a = ap.parse_args()
    run = Path(a.run)

    srv = viser.ViserServer(host="0.0.0.0", port=a.port)
    print(f"viser: http://<this machine>:{a.port}")
    cfg = yaml.safe_load(ROBOT_YML.read_text())["kinematics"]
    spheres = cfg["collision_spheres"]
    fk = URDFFK(cfg["urdf_path"])
    names = fk.actuated_joint_names()

    state = {"seen": {}, "scene": None, "tree": None, "grasps": None, "conf": None, "traj": None, "meshes": {}, "sph": {}}
    log_md = srv.gui.add_markdown("(log)")
    crop = srv.gui.add_slider("scene radius around object (m)", 0.1, 3.0, 0.05, 3.0)
    gsel = srv.gui.add_slider("grasp #", 0, 1, 1, 0)
    tsel = srv.gui.add_slider("trajectory frame", 0, 1, 1, 0)
    show_sph = srv.gui.add_checkbox("collision spheres", True)
    info = srv.gui.add_markdown("")

    def fresh(p):
        m = p.stat().st_mtime if p.exists() else None
        if m is not None and state["seen"].get(p) != m:
            state["seen"][p] = m
            return True
        return False

    def draw_scene():
        if state["scene"] is None:
            return
        pts, col, is_obj, keep, cam = state["scene"]
        c = state["obj_c"]
        near = np.linalg.norm(pts - c, axis=1) < crop.value
        m = keep & ~is_obj & near
        srv.scene.add_point_cloud("scene", pts[m].astype(np.float32), col[m], point_size=0.004)
        state["tree"] = cKDTree(pts[m]) if m.any() else None
        srv.scene.add_point_cloud("object", pts[is_obj].astype(np.float32),
                                  np.tile([255, 0, 0], (is_obj.sum(), 1)).astype(np.uint8), point_size=0.006)
        print("scene drawn:", int(m.sum()), "obj", int(is_obj.sum()), flush=True)
        info.content = f"scene points shown {int(m.sum())} / object {int(is_obj.sum())} / camera at {np.round(cam, 2).tolist()}"
        draw_robot()

    def joints_at(i):
        if state["traj"] is not None:
            return state["traj"][i]
        j = json.loads((run / "capture/joints.json").read_text())
        return np.array([j.get(n, 0.0) for n in names])

    def draw_robot():
        try:
            q = joints_at(tsel.value)
        except Exception:
            return
        for i, (lv, T) in enumerate(fk.link_poses_with_visual_offset(list(q))):
            key = f"robot/{lv.link_name}_{i}"
            h = state["meshes"].get(key)
            wxyz = viser.transforms.SO3.from_matrix(T[:3, :3]).wxyz
            if h is None:
                state["meshes"][key] = srv.scene.add_mesh_trimesh(key, lv.mesh, position=T[:3, 3], wxyz=wxyz)
            else:
                h.position = T[:3, 3]; h.wxyz = wxyz
        # collision spheres at this pose
        poses = fk.fk(list(q), link_names=list(spheres.keys()))
        n_red = 0
        for ln, sl in spheres.items():
            T = poses[ln]
            for k, s in enumerate(sl):
                if s["radius"] < 0:
                    continue
                c = (T @ np.append(s["center"], 1))[:3]
                clr = float(state["tree"].query(c)[0]) - s["radius"] if state["tree"] is not None else 9.0
                red = clr < a.margin; n_red += red
                key = f"sph/{ln}_{k}"
                state["sph"][key] = srv.scene.add_icosphere(
                    key, radius=s["radius"], position=c, color=(220, 40, 40) if red else (60, 200, 90),
                    opacity=0.35, visible=show_sph.value)
        print("robot drawn, red spheres:", n_red, flush=True)
        info.content += f"  | spheres closer than {a.margin*100:.0f} cm to scene: {n_red}"

    def draw_grasps():
        g = state["grasps"]
        if g is None:
            return
        from graspgenx.utils.viser_utils import visualize_x_grasp, get_color_from_score
        from graspgenx.x_grippers import resolve_gripper_info
        prof = yaml.safe_load(Path(GGX + "/end2end/robots/ffw_sg2_right_arm.yaml").read_text())
        gi = resolve_gripper_info(prof["graspgen"]["gripper_name"], prof["graspgen"].get("assets_dir") or
                                  GGX + "/ext/gripper_descriptions/gripper_descriptions/assets")
        colors = get_color_from_score(state["conf"], use_255_scale=True)
        for i, T in enumerate(g):
            sel = i == gsel.value
            visualize_x_grasp(srv, f"grasps/g_{i:03d}", T, color=[255, 255, 255] if sel else colors[i],
                              gripper_info=gi, linewidth=3.0 if sel else 0.5)
        print("grasps drawn:", len(g), flush=True)
        info.content += f"  | grasp {gsel.value}: conf {state['conf'][gsel.value]:.3f}"

    for s in (crop, ):
        s.on_update(lambda _: draw_scene())
    gsel.on_update(lambda _: (draw_scene(), draw_grasps()))
    tsel.on_update(lambda _: draw_robot())
    show_sph.on_update(lambda _: [setattr(h, "visible", show_sph.value) for h in state["sph"].values()])

    while True:
        if fresh(run / "capture/depth.npy") and (run / "capture/seg.png").exists():
            try:
                state["scene"] = load_capture(run / "capture")
                pts, _, is_obj, _, _ = state["scene"]
                state["obj_c"] = pts[is_obj].mean(0) if is_obj.any() else pts.mean(0)
                draw_scene()
            except Exception as e:
                print("capture:", e)
        if fresh(run / "grasps.json"):
            d = json.loads((run / "grasps.json").read_text())
            state["grasps"] = np.array(d["grasps"]); state["conf"] = np.array(d["confidence"])
            gsel.max = max(1, len(state["grasps"]) - 1)
            draw_grasps()
        if fresh(run / "trajectory.json"):
            d = json.loads((run / "trajectory.json").read_text())
            state["traj"] = np.array([f["joint_position"] for f in d["frames"]])
            tsel.max = len(state["traj"]) - 1
            draw_robot()
        if fresh(run / "e2e.log"):
            tail = (run / "e2e.log").read_text().splitlines()[-12:]
            log_md.content = "```\n" + "\n".join(l[-160:] for l in tail) + "\n```"
        time.sleep(1.0)


if __name__ == "__main__":
    main()
