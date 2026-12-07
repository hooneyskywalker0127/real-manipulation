# The AI Worker task scene in Isaac Sim, standing in for the real robot at both ends of the pipeline:
#
#   capture <out_dir>               the head ZED's left image + depth + K + the joint state, nothing else -- exactly
#                                   what the real robot hands over (tools/aiw_prepare_capture.py takes it from here)
#   play <trajectory.json> <out_dir>  stream the planned [arm_r_joint1..7, gripper_r_joint1] rows to the joint drives,
#                                   one row per physics step at the trajectory's fps, as the real arm_r_controller
#                                   would execute them; record the head view and a side view to mp4 and log the
#                                   bottle's height so the pick and the put-down are measured, not eyeballed
#
#   robot <out_dir> [port]          the simulated robot behind ROS 2, the way the real one sits behind its bringup:
#                                   starts at ai_worker's home pose (every arm/head/lift joint 0), streams the joint
#                                   state and the head ZED to tools/aiw_sim_ros.py over a localhost socket and runs the
#                                   joint trajectories that node's controller actions receive; records side | head to
#                                   full.mp4 and every frame's wall time + every goal to robot_events.jsonl
#
#                                   NAV=1: the robot starts at NAV_START ("x,y,yaw" in the map, default -7.0,3.5,0) and
#                                   drives on /cmd_vel (docs/isaac_nav2_design.md): the base's world anchor is moved by the
#                                   integrated velocity, odometry / simulated clock / both RTX lidars go to the ROS side;
#                                   the side camera follows the robot
#
#   env_isaaclab:  python tools/aiw_isaac.py capture work/aiw/run1/capture
#                  python tools/aiw_isaac.py play work/aiw/run1/trajectory.json work/aiw/run1
#   GUI=1 shows the window instead of running headless.
#
# Drive gains are ROBOTIS's own Isaac Lab actuator config (cyclo_lab origin/main
# source/cyclo_lab/cyclo_lab/assets/robots/FFW_SG2.py:104-150), written through the PhysX tensor API in SI units the
# way Isaac Lab's ImplicitActuator writes them.
import json
import math
import os
import sys
import time

from isaacsim import SimulationApp

MODE = sys.argv[1]
app = SimulationApp({"headless": os.environ.get("GUI") != "1", "width": 1280, "height": 720})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.api import SimulationContext  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.prims import Articulation, RigidPrim  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCENE = os.path.join(R, "scenes", os.environ.get("SCENE", "warehouse_ffw_sg2_task.usda"))   # SCENE=<file in scenes/>
ROBOT = "/World/FFW_SG2/ffw_sg2_follower"
CAM = f"{ROBOT}/head_link2/zed/cam_head"
TARGET = "/World/Target"
NAV = os.environ.get("NAV") == "1"
NAV_START = tuple(float(v) for v in os.environ.get("NAV_START", "-7.0,3.5,0.0").split(","))   # map x, y, yaw
W, H = 672, 376                                   # ZED Mini VGA (FFW_SG2_real.usda doc, ai_worker zedm.yaml)
ARM = [f"arm_r_joint{i}" for i in range(1, 8)]
GRIP = "gripper_r_joint1"
# name pattern -> (stiffness, damping, effort limit, velocity limit), cyclo_lab FFW_SG2.py
GAINS = [(("lift_joint",), (10000.0, 100.0, 1e6, 0.2)),
         (("arm_l_joint1", "arm_l_joint2", "arm_r_joint1", "arm_r_joint2"), (600.0, 30.0, 61.4, 15.0)),
         (tuple(f"arm_{s}_joint{i}" for s in "lr" for i in (3, 4, 5, 6)), (600.0, 20.0, 31.7, 15.0)),
         (("arm_l_joint7", "arm_r_joint7"), (200.0, 3.0, 5.1, 6.0)),
         (("gripper_l_joint1", "gripper_r_joint1"), (100.0, 4.0, 30.0, 2.2)),
         (tuple(f"gripper_{s}_joint{i}" for s in "lr" for i in (2, 3, 4)), (0.0, 0.0, 1.0, 10.0)),
         (("head_joint1", "head_joint2"), (150.0, 3.0, 30.0, 2.0))]


sim = None


def robot_physics(stage):
    """ROBOTIS's own spawn properties for this robot (cyclo_lab FFW_SG2.py:26-34), applied the way Isaac Lab's spawner
    applies them -- to every rigid body under the robot and to its articulation root. Gravity off on the robot:
    the real Dynamixels hold position with their own loop; with gravity and these PD gains the lift sagged 2.5 cm
    and the arm with it, and a wrist planned 2 cm over the desk dragged along it."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT).GetParent()):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            rb.CreateDisableGravityAttr().Set(True)
            rb.CreateMaxDepenetrationVelocityAttr().Set(5.0)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            ar = PhysxSchema.PhysxArticulationAPI.Apply(prim)
            ar.CreateEnabledSelfCollisionsAttr().Set(True)
            ar.CreateSolverPositionIterationCountAttr().Set(32)
            ar.CreateSolverVelocityIterationCountAttr().Set(1)
    # the robot stands still: fix the base where it stands, as cyclo_lab's current FFW_SG2.usd has its world FixedJoint
    # enabled (Isaac Lab fix_root_link sets the same attribute, schemas.py:184). The asset's joint frame is the origin;
    # put it at the root link's world pose the way omni.physx createJoint does for a joint to the world (utils.py:484-492),
    # or the robot is pulled to (0, 0, 0). Off, the gravity-free body drifted back under the arm's reaction.
    # fingertip friction: ROBOTIS's own fingertip material for its AI Worker hands (cyclo_lab FFW_SH5.py:36-42, static
    # 2.0 / dynamic 1.8, combine max, bound to the fingertip collisions :144-161). The RH-P12-RN's fingertip material
    # is not published; borrowed from ROBOTIS's SH5. With PhysX's default 0.5 the top-down box grasp (run8, fingers
    # 1.4 cm over the box's top edge) let the box slip out at the lift; with this the same plan lifted it 19.4 cm.
    mat = UsdShade.Material.Define(stage, "/World/FingerTipPhysicsMaterial")
    m = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    m.CreateStaticFrictionAttr(2.0); m.CreateDynamicFrictionAttr(1.8); m.CreateRestitutionAttr(0.0)
    pm = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
    pm.CreateFrictionCombineModeAttr("max"); pm.CreateRestitutionCombineModeAttr("min")
    for f in ("r2", "l2"):                              # the distal fingers, the ones that touch the object
        q = stage.GetPrimAtPath(f"{ROBOT}/right_gripper/gripper_r_rh_p12_rn_{f}/collisions/{f}/mesh")
        UsdShade.MaterialBindingAPI.Apply(q).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")
    fj = UsdPhysics.Joint(stage.GetPrimAtPath(f"{ROBOT}/FixedJoint"))
    pose = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(f"{ROBOT}/world")).RemoveScaleShear()
    fj.GetLocalPos0Attr().Set(Gf.Vec3f(pose.ExtractTranslation()))
    fj.GetLocalRot0Attr().Set(Gf.Quatf(pose.ExtractRotationQuat()))
    fj.GetJointEnabledAttr().Set(True)
    global _fj, _pose0
    _fj, _pose0 = fj, pose
    if NAV:
        set_base(*NAV_START)


def set_base(x, y, yaw):
    """Stand the fixed base at map (x, y, yaw): the world end of its FixedJoint is where the body is held, so moving that
    anchor drags the whole robot (arms held by their drives as before). The scene's own pose is yaw 0 on the same floor."""
    r0 = _pose0.ExtractRotation()
    yaw0 = math.atan2(_pose0[0][1], _pose0[0][0])            # Gf matrices are row-vector: row 0 is the image of x
    rot = r0 * Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw - yaw0))      # Gf: left factor first, then turn about world z
    z = _pose0.ExtractTranslation()[2]
    _fj.GetLocalPos0Attr().Set(Gf.Vec3f(x, y, z))
    _fj.GetLocalRot0Attr().Set(Gf.Quatf(rot.GetQuat()))


CHASE = "/World/chase_cam"


def make_chase_cam():
    """A camera the robot carries: the side view of the work (the GUI start view) at the robot's own position and heading."""
    cam = UsdGeom.Camera.Define(omni.usd.get_context().get_stage(), CHASE)
    cam.GetFocalLengthAttr().Set(24.0)                 # rep.create.camera's default, the look of the fixed side camera


def follow(x, y, yaw):
    from isaacsim.core.utils.viewports import set_camera_view
    c, s = math.cos(yaw), math.sin(yaw)
    at = lambda a, b: (x + a * c - b * s, y + a * s + b * c)      # the fixed side camera's offsets from the robot at the desk
    (ex, ey), (tx, ty) = at(1.48, -1.53), at(0.28, -0.08)
    set_camera_view(eye=[ex, ey, 1.9], target=[tx, ty, 0.9], camera_prim_path=CHASE)


_lid_ops = []


def place_lidars(x, y, yaw):
    """Stand each scanner where its mount is on the base at map (x, y, yaw), at the base's height plus the mount's."""
    for op, (mx, my, myaw), z in _lid_ops:
        c, s = math.cos(yaw), math.sin(yaw)
        wx, wy = x + mx * c - my * s, y + mx * s + my * c
        op.Set(Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw + myaw))) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(wx, wy, z)))


def make_lidars():
    """Both RTX lidars as (mount in base_link (x, y, yaw), point-cloud annotator); the mount is read from the stage."""
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension("isaacsim.sensors.rtx"); app.update()
    st = omni.usd.get_context().get_stage()
    xc = UsdGeom.XformCache()
    inv = xc.GetLocalToWorldTransform(st.GetPrimAtPath(f"{ROBOT}/world")).GetInverse()
    out = []
    for k in "lr":
        path = f"{ROBOT}/world/lidar_{k}_link/lidar_{k}"
        m = xc.GetLocalToWorldTransform(st.GetPrimAtPath(path)) * inv
        mount = (float(m.ExtractTranslation()[0]), float(m.ExtractTranslation()[1]), math.atan2(m[0][1], m[0][0]))
        # the USD's own lidar prim is a one-beam stub (numChannels 0): a scanner stands at the stage root
        # (a prim added or switched off inside the robot makes PhysX re-parse it) and follows the base, see place_lidars
        _, sensor = omni.kit.commands.execute("IsaacSensorCreateRtxLidar", path=f"aiw_scan_{k}")
        xf = UsdGeom.Xformable(sensor); xf.ClearXformOpOrder()
        _lid_ops.append((xf.AddTransformOp(), mount, _pose0.ExtractTranslation()[2] + float(m.ExtractTranslation()[2])))
        rp = rep.create.render_product(sensor.GetPath().pathString, [1, 1], name=f"lidar_{k}")
        a = rep.AnnotatorRegistry.get_annotator("IsaacExtractRTXSensorPointCloudNoAccumulator"); a.attach([rp.path])
        print(f"[aiw_isaac] lidar_{k}: mount in base (x {mount[0]:.3f}, y {mount[1]:.3f}, yaw {mount[2]:.3f}); "
              f"URDF has x -0.112, y {'+' if k == 'l' else '-'}0.240, yaw {'+' if k == 'l' else '-'}1.571", flush=True)
        out.append((mount, a))
    return out


def read_scan(lidars, body=0.4):
    """[(mount, azimuth[], range[])] for tools/aiw_scan_merge.py: the sensor's own +-135 deg sector, the points within 1 degree of its scan plane,
    and not the robot's own body (nearer than its footprint radius to base_link)."""
    res = []
    for (mx, my, myaw), a in lidars:
        d = a.get_data()
        pts = np.asarray(d["data"] if d else [], np.float32).reshape(-1, 3)
        pts = pts[np.abs(np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1]))) < math.radians(1.0)]      # the horizontal ring of the default pattern
        az, rg = np.arctan2(pts[:, 1], pts[:, 0]), np.hypot(pts[:, 0], pts[:, 1])
        bx, by = mx + rg * np.cos(myaw + az), my + rg * np.sin(myaw + az)
        keep = (np.abs(az) <= math.radians(135)) & (np.hypot(bx, by) > body)
        res.append(((mx, my, myaw), az[keep], rg[keep]))
    return res


def start(rendering_dt=1 / 60):
    """Open the scene and run it on a fixed clock: Isaac Sim's SimulationContext steps physics at physics_dt and
    advances the timeline by rendering_dt per step (simulation_context.py:430-470). Driving the scene with bare
    app.update() leaves time to the wall clock -- a slow first render frame (0.15 s) then dropped the bottle
    through the desk."""
    global sim
    omni.usd.get_context().open_stage(SCENE)
    for _ in range(20):
        app.update()
    if os.environ.get("GUI") == "1":                    # window opens on the robot and the bottle, front-right of the desk
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=[-1.2, -4.4, 1.9], target=[-2.4, -2.95, 0.9])
    robot_physics(omni.usd.get_context().get_stage())
    sim = SimulationContext(physics_dt=1 / 60, rendering_dt=rendering_dt, stage_units_in_meters=1.0)
    sim.play()
    sim.step()
    art = Articulation(prim_paths_expr=ROBOT)
    art.initialize()
    names = list(art.dof_names)
    kp, kd, ef, vl = (np.array([[next((g[k] for pat, g in GAINS if n in pat), None) for n in names]], dtype=object)
                      for k in range(4))
    idx = [i for i, n in enumerate(names) if kp[0, i] is not None]
    f = lambda a: np.array([[a[0, i] for i in idx]], dtype=np.float32)
    art.set_gains(kps=f(kp), kds=f(kd), joint_indices=np.array(idx))
    art.set_max_efforts(f(ef), joint_indices=np.array(idx))
    art.set_max_joint_velocities(f(vl), joint_indices=np.array(idx))
    hold = art.get_joint_positions()                    # the scene's start pose (JointStateAPI), held by the drives
    art.set_joint_position_targets(hold)
    for _ in range(120):                                # 2 s: drives settle, the bottle comes to rest on the desk
        sim.step()
    return art, names


def camera_K():
    c = UsdGeom.Camera(omni.usd.get_context().get_stage().GetPrimAtPath(CAM))
    f, ha, va = c.GetFocalLengthAttr().Get(), c.GetHorizontalApertureAttr().Get(), c.GetVerticalApertureAttr().Get()
    return np.array([[f * W / ha, 0, W / 2], [0, f * H / va, H / 2], [0, 0, 1.0]])


_bottle = None


def in_base(art, link):
    """A link's position in base_link (the frame trajectory.json's parts are in), from the articulation's physics state."""
    v = art._physics_view
    names = v.shared_metatype.link_names
    T = np.asarray(v.get_link_transforms())[0]             # (links, 7): xyz, quat xyzw
    p, b = T[names.index(link)], T[names.index("base_link" if "base_link" in names else "world")]
    x, y, z, w = b[3:]
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return np.round(R.T @ (p[:3] - b[:3]), 3)


def target_z():
    """The bottle's height from the physics state (USD is not guaranteed to be written back while simulating)."""
    global _bottle
    if _bottle is None:
        _bottle = RigidPrim(prim_paths_expr=TARGET); _bottle.initialize()
    return float(_bottle.get_world_poses()[0][0][2])


def capture(out):
    os.makedirs(out, exist_ok=True)
    art, names = start()
    rp = rep.create.render_product(CAM, (W, H))
    rgb_a = rep.AnnotatorRegistry.get_annotator("rgb"); rgb_a.attach([rp])
    dep_a = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"); dep_a.attach([rp])
    for _ in range(10):
        sim.step()
    rep.orchestrator.step(rt_subframes=8)
    rgb = np.asarray(rgb_a.get_data())[..., :3]
    depth = np.asarray(dep_a.get_data(), np.float32)
    depth[~np.isfinite(depth)] = 0.0
    Image.fromarray(rgb).save(os.path.join(out, "rgb.png"))
    np.save(os.path.join(out, "depth.npy"), depth)
    json.dump({"K": camera_K().tolist(), "width": W, "height": H}, open(os.path.join(out, "camera_info.json"), "w"))
    q = art.get_joint_positions()[0]
    json.dump({n: float(v) for n, v in zip(names, q)}, open(os.path.join(out, "joints.json"), "w"), indent=1)
    print(f"[aiw_isaac] capture {out}: depth {float(depth[depth > 0].min()):.2f}..{float(depth.max()):.2f} m, "
          f"bottle z {target_z():.3f}", flush=True)


def play(traj_path, out):
    import imageio
    os.makedirs(out, exist_ok=True)
    traj = json.load(open(traj_path))
    rows = np.array([f["joint_position"] for f in traj["frames"]], np.float32)
    art, names = start(rendering_dt=1 / float(traj.get("fps", 60)))   # one trajectory row per step, at its own rate
    cols = [names.index(n) for n in ARM + [GRIP]]
    side = rep.create.camera(position=(-1.2, -4.4, 1.9), look_at=(-2.4, -2.95, 0.9))   # the GUI start view: robot + bottle
    rps = {"head": rep.create.render_product(CAM, (W, H)), "side": rep.create.render_product(side, (960, 540))}
    anns = {}
    for k, rp in rps.items():
        anns[k] = rep.AnnotatorRegistry.get_annotator("rgb"); anns[k].attach([rp])
    rep.orchestrator.set_capture_on_play(False)        # frames are taken by step() below (test_sdg_useful_snippets.py:133)
    writer = imageio.get_writer(os.path.join(out, "full.mp4"), fps=int(traj.get("fps", 60)))   # one video: side | head
    z0 = target_z(); zs = []
    print(f"[aiw_isaac] before play: bottle z {z0:.3f}", flush=True)
    tgt = art.get_joint_positions()
    for t, row in enumerate(rows):
        tgt[0, cols] = row[:len(cols)]
        art.set_joint_position_targets(tgt)
        sim.step()
        # Isaac Sim's own capture-while-simulating pattern (test_sdg_useful_snippets.py:234): step the replicator
        # without advancing time or pausing the timeline, then read the annotators; get_data() alone is empty
        rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
        head = Image.fromarray(np.asarray(anns["head"].get_data())[..., :3]).resize((960, 540))
        writer.append_data(np.concatenate([np.asarray(anns["side"].get_data())[..., :3], np.asarray(head)], axis=1))
        zs.append(target_z())
        if t % 60 == 0 or t < 8:
            print(f"[aiw_isaac] frame {t}/{len(rows)} bottle xyz {np.round(_bottle.get_world_poses()[0][0], 3).tolist()}  in base: arm_r_link7 "
                  f"{in_base(art, 'arm_r_link7')}  err "
                  f"{np.round(art.get_joint_positions()[0, cols] - row[:len(cols)], 2)}", flush=True)
    writer.close()
    zs = np.array(zs)
    end = np.round(_bottle.get_world_poses()[0][0], 3).tolist()           # in the bin or back on the desk
    json.dump({"target_end_world": end, "bottle_z_start": z0, "bottle_z_max": float(zs.max()), "bottle_z_end": float(zs[-1]),
               "lifted_m": float(zs.max() - z0), "back_on_desk_m": float(zs[-1] - z0)},
              open(os.path.join(out, "result.json"), "w"), indent=1)
    print(f"[aiw_isaac] play done: bottle lifted {zs.max() - z0:+.3f} m, end {zs[-1] - z0:+.3f} m from where it stood, "
          f"at {end} (world)",
          flush=True)


def robot(out, port=6017):
    import imageio
    from multiprocessing.connection import Listener
    os.makedirs(out, exist_ok=True)
    art, names = start(rendering_dt=1 / 30)
    # ai_worker's follower bringup ends at 'home': every arm, head and lift joint 0 (ffw_sg2_follower_initial_positions
    # .yaml). The passive finger joints (gripper_*_joint2-4) follow joint1 and are left to it.
    home = art.get_joint_positions()
    groups = {"arm_l_controller": [f"arm_l_joint{i}" for i in range(1, 8)] + ["gripper_l_joint1"],
              "arm_r_controller": ARM + [GRIP], "head_controller": ["head_joint1", "head_joint2"],
              "lift_controller": ["lift_joint"]}
    for js in groups.values():
        for n in js:
            home[0, names.index(n)] = 0.0
    art.set_joint_positions(home); art.set_joint_position_targets(home)
    for _ in range(60):
        sim.step()
    if NAV:
        make_chase_cam(); follow(*NAV_START)
        side = CHASE
        lidars = make_lidars()
        place_lidars(*NAV_START)
    else:
        side = rep.create.camera(position=(-1.2, -4.4, 1.9), look_at=(-2.4, -2.95, 0.9))
    rps = {"head": rep.create.render_product(CAM, (W, H)), "side": rep.create.render_product(side, (960, 540))}
    anns = {k: rep.AnnotatorRegistry.get_annotator("rgb") for k in rps}
    for k in rps:
        anns[k].attach([rps[k]])
    dep = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"); dep.attach([rps["head"]])
    if not NAV:                                         # NAV: capture on every step; the orchestrator's step stops the RTX lidar's scans
        rep.orchestrator.set_capture_on_play(False)
    K = camera_K()
    events = open(os.path.join(out, "robot_events.jsonl"), "w")
    ev = lambda **kw: (events.write(json.dumps(kw) + "\n"), events.flush())
    lis = Listener(("127.0.0.1", port), authkey=b"aiw-sim")
    print(f"[aiw_isaac] robot: waiting for tools/aiw_sim_ros.py on {port}", flush=True)
    conn = lis.accept()
    print("[aiw_isaac] robot: ROS side connected", flush=True)
    writer = imageio.get_writer(os.path.join(out, "full.mp4"), fps=30)
    tgt = art.get_joint_positions()
    active, f, simt = {}, 0, 0.0
    z0 = target_z(); zs = []
    bx, by, byaw = NAV_START                           # where the base is (map frame); /cmd_vel moves it
    vel, t_vel = (0.0, 0.0, 0.0), -9.0
    while True:
        try:
            while conn.poll():
                m = conn.recv()
                if m[0] == "vel":
                    vel, t_vel = m[1:4], simt
                elif m[0] == "traj":
                    _, ctrl, jn, times, pos = m
                    active[ctrl] = ([names.index(n) for n in jn], np.array(times), np.array(pos, np.float32), simt)
                    ev(frame=f, wall=time.time(), kind="goal", controller=ctrl, points=len(times), duration=times[-1])
        except (EOFError, OSError):
            break
        for ctrl in list(active):
            cols, times, pos, t0 = active[ctrl]
            tt = simt - t0
            for k, c in enumerate(cols):
                tgt[0, c] = np.interp(tt, times, pos[:, k])
            if tt >= times[-1]:
                del active[ctrl]
                conn.send(("done", ctrl)); ev(frame=f, wall=time.time(), kind="done", controller=ctrl)
        art.set_joint_position_targets(tgt)
        if NAV:
            vx, vy, wz = vel if simt - t_vel < 1.0 else (0.0, 0.0, 0.0)     # the controller's cmd_vel_timeout
            bx += (vx * math.cos(byaw) - vy * math.sin(byaw)) / 30; by += (vx * math.sin(byaw) + vy * math.cos(byaw)) / 30
            byaw += wz / 30
            set_base(bx, by, byaw)
            place_lidars(bx, by, byaw)
            follow(bx, by, byaw)
        sim.step(); simt += 1 / 30
        if not NAV:
            rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
        if np.ndim(anns["head"].get_data()) < 3 or np.ndim(anns["side"].get_data()) < 3:
            continue                                   # NAV (no orchestrator step): the first steps have no frame yet
        head = np.asarray(anns["head"].get_data())[..., :3]
        writer.append_data(np.concatenate([np.asarray(anns["side"].get_data())[..., :3],
                                           np.asarray(Image.fromarray(head).resize((960, 540)))], axis=1))
        q = art.get_joint_positions()[0]
        try:
            if NAV:
                conn.send(("clock", simt))                    # first, so every stamp after it is simulated time
            conn.send(("js", names, q.tolist()))
            if NAV:                                           # odometry starts at the start pose (the AMCL initial pose)
                c, sn = math.cos(NAV_START[2]), math.sin(NAV_START[2])
                dx, dy = bx - NAV_START[0], by - NAV_START[1]
                conn.send(("odom", dx * c + dy * sn, -dx * sn + dy * c, byaw - NAV_START[2], vx, vy, wz))
                if f % 3 == 0:
                    conn.send(("scan", read_scan(lidars)))
                if f % 30 == 0:                               # is the anchor really dragging the robot?
                    wp = art.get_world_poses()[0][0]
                    print(f"[aiw_isaac] nav: base commanded ({bx:.2f}, {by:.2f}), articulation at ({wp[0]:.2f}, {wp[1]:.2f})", flush=True)
            if f % 10 == 0:                                   # the ZED at 3 Hz is plenty for one still frame
                d = np.asarray(dep.get_data(), np.float32); d[~np.isfinite(d)] = 0.0
                conn.send(("img", head.copy(), d, K))
        except (BrokenPipeError, OSError):
            break
        zs.append(target_z())
        ev(frame=f, wall=time.time(), kind="frame") if f % 30 == 0 else None
        f += 1
    writer.close()
    end = np.round(_bottle.get_world_poses()[0][0], 3).tolist()
    json.dump({"target_end_world": end, "bottle_z_start": z0, "bottle_z_max": float(max(zs)),
               "bottle_z_end": float(zs[-1]), "lifted_m": float(max(zs) - z0), "frames": f},
              open(os.path.join(out, "result.json"), "w"), indent=1)
    print(f"[aiw_isaac] robot: {f} frames, lifted {max(zs) - z0:+.3f} m, ended at {end}", flush=True)


if MODE == "robot":
    robot(sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 6017)
elif MODE == "view":                                       # GUI=1 ... view: the scene at its start pose, until closed
    start()
    while app.is_running():
        sim.step()
elif MODE == "capture":
    capture(sys.argv[2])
elif MODE == "play":
    play(sys.argv[2], sys.argv[3])
    while os.environ.get("GUI") == "1" and app.is_running():   # keep the window up until it is closed
        sim.step()
else:
    raise SystemExit(f"unknown mode {MODE}")
app.close()
