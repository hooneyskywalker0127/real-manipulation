"""Find the thing the sentence names, in the picture the robot just took.

Up to now the capture was told which prims are pickable (`obj_1`, `obj_plan`)
by the simulator's own semantic labels, and GraspGenX was pointed at one of
them by name. Nothing understood "box". This is the step in front of that:
the robot is told, in words, what to pick up, and the words are grounded in
the RGB frame by NVIDIA C-RADIO -- the same model and the same text matching
cuRobo's own perception tutorial uses
(curobo/examples/getting_started/feature_mapping.py: CRadioInference, its
``extract_patch_features``, ``project_features`` and ``encode_text``). The
tutorial fuses the features into a TSDF and scores map blocks against a
prompt; here there is one frame, so the same score is taken per image patch.

What comes out is written back into the capture in the one form GraspGenX
already reads (graspgenx.utils.scene_loaders.load_realworld_scene): a new
``obj_<label>`` entry in ``label_map`` and its pixels in ``seg.png``. The
grasp side stays untouched; it is simply pointed at the object the sentence
picked.

    python grasp/find_by_text.py CAPTURE_DIR "box" [--on "table"] \
        [--label obj_lang] [--scale 2] [--adaptor clip]

--on names the surface the object has to be resting on ("the box on the
desk"): components matching the object prompt are kept only if they sit just
above a component matching the support prompt. Without it the strongest
match wins.

Prints ``FOUND <label> <n_px> <x> <y> <z>`` (object centre in the cell frame)
or ``NOT FOUND``, and exits 0 / 2 accordingly, so a search loop can turn and
look again.
"""
import json
import os
import sys

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image

sys.path.insert(0, os.environ.get("GGX", "/home/sehoon/Projects/GraspGenX"))
from graspgenx.utils.scene_loaders import (  # noqa: E402
    depth_to_camera_xyz, transform_xyz)


def _arg(flag, default):
    return sys.argv[sys.argv.index(flag) + 1] if flag in sys.argv else default


# Prompts the query is scored AGAINST. A cosine score on its own is not a
# decision -- SigLIP/CLIP similarities sit in a narrow band for every patch --
# so each patch is asked which of these it is most like, and the query wins
# or loses per patch. The list is the cell's own furniture, nothing else.
BACKGROUND = ["floor", "wall", "table", "shelf", "robot arm", "ceiling"]


def score_map(model, rgb, prompts, scale):
    """Per-pixel probability of each prompt, (P, H, W), from C-RADIO patches."""
    H, W = rgb.shape[:2]
    img = torch.from_numpy(rgb).to(model.device)
    if scale != 1:
        # A small object far away covers one or two 16 px patches. Feeding
        # the frame enlarged gives it several; RADIO takes any resolution.
        t = img.permute(2, 0, 1).float().unsqueeze(0)
        t = F.interpolate(t, scale_factor=scale, mode="bilinear",
                          align_corners=False)
        img = t[0].permute(1, 2, 0).round().clamp(0, 255).to(torch.uint8)
    feats = model.extract_patch_features(img)              # (Hp, Wp, D)
    Hp, Wp, D = feats.shape
    proj = model.project_features(feats.reshape(-1, D))    # (Hp*Wp, Dt)
    text = model.encode_text(prompts)                      # (P, Dt)
    sim = proj.float() @ text.float().T                    # (Hp*Wp, P)
    # 100 is CLIP's own logit scale; the same temperature the teachers were
    # trained with.
    prob = torch.softmax(100.0 * sim, dim=-1).T.reshape(len(prompts), Hp, Wp)
    prob = F.interpolate(prob.unsqueeze(0), size=(H, W), mode="bilinear",
                         align_corners=False)[0]
    return prob.cpu().numpy()


def components(mask, min_px, depth=None, tol=0.15):
    """Connected regions of `mask`, each trimmed to one depth.

    A 16 px patch is coarser than a small object far away, so a region that
    wins the prompt spills onto whatever is behind it -- measured, 474 px
    won 'box' where the box itself is 416, and the spill sat on the wall
    three metres further back. Keep only the pixels within `tol` of the
    region's median depth; the object is at one distance, the spill is not.
    """
    from scipy import ndimage
    lab, n = ndimage.label(mask)
    out = []
    for i in range(1, n + 1):
        m = lab == i
        if depth is not None and m.any():
            med = float(np.median(depth[m]))
            m = m & (np.abs(depth - med) < tol)
        if m.sum() >= min_px:
            out.append(m)
    return out


def resting_gap(m, supports, xyz, above=None):
    """How far the region's underside is above the nearest support surface.

    'On the desk' is a claim about geometry as much as words: the thing's
    bottom sits at the desk's top. So the support prompt is used to find the
    desk as a region, and the gap between that region's top (near the
    object's footprint) and the object's bottom is what decides. Measured on
    the far frame: box on the desk +0.01 m, crate on the rack +0.36 m above
    the nearest 'table' pixels, box on the floor -0.65 m below the desk top.
    Asking what the pixels around the object look like instead read the desk
    legs as 'table' under the box on the floor.

    Returns the gap in metres, or None if no support region is near.
    """
    p = xyz[m]
    bottom = float(np.percentile(p[:, 2], 5))
    cx, cy = float(p[:, 0].mean()), float(p[:, 1].mean())
    best = None
    for s in supports:
        q = xyz[s]
        near = (np.abs(q[:, 0] - cx) < 0.25) & (np.abs(q[:, 1] - cy) < 0.25)
        if above is not None:
            # A table top is not at floor level. Around a box on the floor
            # the floor itself and the feet of the desk legs read as 'table'
            # -- measured on the near frame, 8326 px of floor box passed as
            # "on the table" with a gap of 0.00 m -- so pixels down at the
            # floor cannot be the surface something rests on.
            near &= q[:, 2] > above
        if near.sum() < 10:
            continue
        top = float(np.percentile(q[near, 2], 95))
        gap = bottom - top
        if best is None or abs(gap) < abs(best[0]):
            best = (gap, top)
    return best


def grow_above(seed, xyz, valid, top, radius=0.12):
    """Everything standing on the support around the seed is the object.

    The words find the thing; they do not outline it. C-RADIO's 16 px patches
    give back a piece of it -- measured on the near frame, 118 px of a box
    the camera sees 1037 px of, the rest of it voted 'table' against the desk
    top behind it. Its extent is a geometric question once the support is
    known: the points above the desk top within reach of the seed, connected
    in the image, are the box. The tabletop convention every real-world
    segmentation starts from; GraspGenX's own scene loaders assume it.
    """
    from scipy import ndimage
    above = xyz[..., 2] > top + 0.015   # 1.5 cm: the desk top itself read up to 1 cm over the support estimate and joined
    #                                   everything on the desk into one piece (box + bin, AIW 2026-11-03)
    core = seed & above if (seed & above).any() else seed
    c = xyz[core].mean(axis=0)
    r = np.hypot(xyz[..., 0] - c[0], xyz[..., 1] - c[1])
    cand = valid & above & (r < radius)
    # Connected in the image is not touching in the room: a bottle 6 cm from a bin is image-adjacent to it from the
    # head camera, and the bin grew over the bottle (AIW 2026-11-03). Cut the image where neighbouring pixels are more
    # than 1.5 cm apart in 3D, so separate things stay separate.
    gap = np.zeros(cand.shape, bool)
    dx = np.linalg.norm(xyz[:, 1:] - xyz[:, :-1], axis=-1) > 0.015
    dy = np.linalg.norm(xyz[1:] - xyz[:-1], axis=-1) > 0.015
    gap[:, 1:] |= dx; gap[:, :-1] |= dx; gap[1:] |= dy; gap[:-1] |= dy
    cand &= ~gap
    lab, n = ndimage.label(cand | (seed & ~gap))
    ids = set(np.unique(lab[seed])) - {0}
    # and only pieces the words actually lit, compared with the piece they lit most: the bin's seed spilled 1-6 % into
    # the bottle / box beside it (its own wall 73 %) and took them whole; a lone thing lit thinly (11 %, 118 of
    # 1037 px of a box) is still its own best piece
    frac = {i: float((seed & (lab == i)).sum()) / (lab == i).sum() for i in ids}
    ids = {i for i in ids if frac[i] >= 0.25 * max(frac.values(), default=0)}
    if os.environ.get("FBT_DEBUG"):
        print("[grow]", sorted(((int((lab == i).sum()), round(frac[i], 2), np.round(xyz[lab == i].mean(axis=0), 2).tolist())
                                for i in frac), reverse=True)[:6], "kept", len(ids))
    # only what stands above the support: a seed that spilled onto the floor
    # (7965 px of 'box' that was mostly floor, from a kneel) leaves it here
    out = np.isin(lab, list(ids)) & cand
    # the cut pixels on the object's own outline are the object too: left out, they went to the scene cloud and the
    # grasp collision filter threw out 44 of 50 bottle grasps against the bottle's own rim (AIW 2026-11-03)
    return out | (ndimage.binary_dilation(out, iterations=2) & gap & valid & above & (r < radius))


RESTING = (-0.05, 0.10)     # metres between underside and support top


def main():
    cap, query = sys.argv[1], sys.argv[2]
    on = _arg("--on", None)
    label = _arg("--label", "obj_lang")
    scale = float(_arg("--scale", "2"))
    adaptor = _arg("--adaptor", "clip")
    min_px = int(_arg("--min-px", "60"))
    # A region has to look like the word, not merely more like it than the
    # furniture list. Every true find so far scored 0.76-0.95; a patch of
    # floor by the rack that 'hammer' won at 0.45 sent the robot walking
    # there.
    min_p = float(_arg("--min-p", "0.6"))
    # --grow-radius: how far from the words' centre the thing may extend. 0.12 m
    # suits a box or a tool; a 0.6 m crate needs 0.5 or its far half is cut off.
    grow_r = float(_arg("--grow-radius", "0.12"))
    # --reach: a robot that stays where it stands can only take what is within reach of the frame the capture is in
    # (xy distance, metres). Another cardboard box on a table 3.4 m off outscored the one on the desk (AIW 2026-11-03).
    reach = float(_arg("--reach", "inf"))
    # --y-max / --y-min: keep only regions whose centre lies in this y band of the capture frame (base_link: +y left).
    # Four identical cans in a row score alike; the right arm is sent to the right two with --y-max 0.
    y_max = float(_arg("--y-max", "inf")); y_min = float(_arg("--y-min", "-inf"))

    meta = json.load(open(os.path.join(cap, "meta_data.json")))
    rgb = np.asarray(Image.open(os.path.join(cap, "rgb.png")).convert("RGB"))
    depth = np.load(os.path.join(cap, "depth.npy"))
    # Start from the capture as the camera wrote it, every time: the first
    # run keeps a copy, later runs (a different sentence, a fix) do not pile
    # a second answer on top of the first.
    orig = os.path.join(cap, "seg_orig.png")
    if not os.path.exists(orig):
        os.rename(os.path.join(cap, "seg.png"), orig)
        Image.open(orig).save(os.path.join(cap, "seg.png"))
    # More than one thing can be named in one picture ("the clamp on the
    # floor", "the crate on the table"): earlier answers under other labels
    # stay in seg.png; only this label's own earlier answer is redone.
    seg = np.asarray(Image.open(os.path.join(cap, "seg.png")), dtype=np.int32).copy()
    seg_o = np.asarray(Image.open(orig), dtype=np.int32)
    langs = meta.setdefault("language_labels", {})
    if "language" in meta and "label" in meta["language"]:  # older single-answer files
        langs[meta["language"]["label"]] = meta["language"]
    meta.pop("language", None)
    if label in meta["label_map"]:
        _old = meta["label_map"].pop(label)
        seg[seg == _old] = seg_o[seg == _old]
        langs.pop(label, None)
    K = np.asarray(meta["intrinsics"], float)
    cam_pose = np.asarray(meta["camera_pose"], float)
    valid = depth > 0

    from curobo.examples.getting_started.feature_mapping import CRadioInference
    model = CRadioInference(text_adaptor_name=adaptor)
    # --against: the other things the same sentence names ('purple bin' when looking for the box) join the words each
    # patch is scored against, so a patch has to look more like this thing than like them -- C-RADIO's 16 px patches
    # lit 40 % of the box for 'purple bin' when the bin was only scored against the furniture (AIW 2026-11-03)
    against = [w for w in _arg("--against", "").split(",") if w]
    # --drop: background words that ARE the thing this sentence looks for -- 'robot arm' took every pixel of the humanoid the
    # AIW looks for ('humanoid robot' won only floor patches, 11-04 push v1), the way 'robot arm' was meant to take the G1's own
    # arm out of the G1's pictures
    drop = [w for w in _arg("--drop", "").split(",") if w]
    prompts = [query] + ([on] if on else []) + \
        [b for b in BACKGROUND + against if b not in (query, on) and b not in drop]
    prob = score_map(model, rgb, prompts, scale)
    best = prob.argmax(axis=0)
    obj_mask = (best == 0) & valid
    # What an earlier sentence already named is not this one's: 'plastic bin' also lights up a plastic bottle, and
    # taking its pixels would erase the bottle's own label (measured, AIW bin run 2026-11-03).
    claimed = np.zeros_like(obj_mask)
    for _l in langs:
        if _l in meta["label_map"]:
            claimed |= seg == meta["label_map"][_l]
    from scipy import ndimage
    claimed = ndimage.binary_dilation(claimed, iterations=3)   # with the rims grow_above cut off at depth jumps
    obj_mask &= ~claimed
    print(f"[text] '{query}' wins {int(obj_mask.sum())} px against "
          f"{prompts[1:]}")

    xyz = transform_xyz(depth_to_camera_xyz(depth, K), cam_pose)
    cands = [m for m in components(obj_mask, min_px, depth=depth)
             if float(prob[0][m].mean()) >= min_p
             and np.linalg.norm(xyz[m].mean(axis=0)[:2]) <= reach
             and y_min <= xyz[m].mean(axis=0)[1] <= y_max]
    if not cands:
        print("NOT FOUND")
        sys.exit(2)
    supports = components((best == 1) & valid, 200) if on else []
    # Where the floor is, from the pixels that look like floor -- so that a
    # support surface can be required to be above it.
    floor_z = None
    if on and "floor" in prompts:
        fl = (best == prompts.index("floor")) & valid
        if fl.sum() > 500:
            floor_z = float(np.median(xyz[fl][:, 2]))
            print(f"[text] floor seen at z {floor_z:+.3f} ({int(fl.sum())} px)")
        else:
            # Seen from low down and close, the floor is a featureless grey
            # field and the words do not land on it (measured: 0 px of
            # 'floor' from a kneel, with the floor voted 'box'). The floor is
            # still the lowest plane in the picture, so read it off the depth.
            floor_z = float(np.percentile(xyz[valid][:, 2], 3))
            print(f"[text] floor not named; lowest plane in the depth at z "
                  f"{floor_z:+.3f}")
    kept = []
    seed_p = {}                     # the words' score of each region before it is grown
    for i, m in enumerate(cands):
        p_seed = float(prob[0][m].mean())
        c = xyz[m].mean(axis=0)
        line = (f"[text]   '{query}' region {int(m.sum()):5d} px at "
                f"{np.round(c, 2)} p={float(prob[0][m].mean()):.2f}")
        if on:
            # The floor itself is the support when the sentence says so.
            _above = (None if (floor_z is None or on == "floor")
                      else floor_z + 0.10)
            def _floor_gap(mask):
                # The floor is one plane, not a region near the object:
                # measured from the floor pixels' own median height. A 'floor'
                # region found near a shelf box passed it as resting on the
                # floor from 0.59 m up. And the thing has to be low, not just
                # touch the floor somewhere: a rack post labelled 'box' reached
                # the floor at its foot with its bulk 0.75 m up.
                _z = xyz[mask][:, 2]
                if float(np.median(_z)) - floor_z > 0.30:
                    return (9.0, floor_z)
                return (float(np.percentile(_z, 5)) - floor_z, floor_z)
            _on_floor = on == "floor" and floor_z is not None
            got = _floor_gap(m) if _on_floor else resting_gap(m, supports, xyz, above=_above)
            if got is not None and not (RESTING[0] < got[0] < RESTING[1]):
                got = None if _on_floor else got   # a seed that is not on the floor does not grow
            if got is not None:
                # Grow first, judge after. The words may light up only the
                # top of the thing -- measured, 64 px of a box seen edge-on,
                # whose underside then read 0.11 m above the desk and failed
                # the test. What stands on the surface is the whole grown
                # region, so that is what the gap is measured on.
                _g = grow_above(m, xyz, valid, got[1], radius=grow_r) & ~claimed   # nor by growing into it
                if _g.any():
                    m = _g
                got = (_floor_gap(m) if _on_floor
                       else resting_gap(m, supports, xyz, above=_above))
            gap = None if got is None else got[0]
            rests = gap is not None and RESTING[0] < gap < RESTING[1]
            # a thing on the desk stands up from it; a patch of desk top that the words lit (flat, 0.00 m tall) does
            # not -- one outscored the box beside the bin (AIW 2026-11-03)
            if rests and float(np.percentile(xyz[m][:, 2], 95)) - got[1] < 0.02:
                rests = False
                line += " flat"
            line += (f", {'on' if rests else 'NOT on'} '{on}'"
                     + (f" (gap {gap:+.2f} m, {int(m.sum())} px grown)"
                        if gap is not None else " (none near)"))
            if rests:
                kept.append(m)
                seed_p[id(m)] = p_seed
        print(line)

    if on:
        if not kept:
            print(f"[text] {len(cands)} '{query}' region(s), none on '{on}'")
            print("NOT FOUND")
            sys.exit(2)
        cands = kept

    # Strongest match by mean probability, when more than one is left -- the seed's, as printed: a grown region
    # averages in the object's own less word-like sides (the purple bin, 0.92 as seeded, lost to a 0.81 speck at 3.4 m
    # once grown; AIW bin run 2026-11-03).
    chosen = max(cands, key=lambda m: seed_p.get(id(m), float(prob[0][m].mean())))
    # --near X,Y [--near-radius R]: where the object is expected (cell frame), e.g. from a scene graph. With more than
    # one region, the one nearest to it is taken if it is within R (default 0.35 m). 12/07, real robot: 'Yellow-Lidded
    # Container' scored 0.85 on the can and 0.90 on an orange snack packet 0.7 m to its side; the strongest match sent
    # the robot to the packet, while the scene graph had the can 0.12 m from the first region.
    near = _arg("--near", None)
    if near and len(cands) > 1:
        nx, ny = (float(v) for v in near.split(",")); rad = float(_arg("--near-radius", "0.35"))
        dist = [float(np.hypot(*(xyz[m][:, :2].mean(axis=0) - np.array([nx, ny])))) for m in cands]
        k = int(np.argmin(dist))
        if dist[k] <= rad:
            if cands[k] is not chosen:
                print(f"[text] --near ({nx:.2f}, {ny:.2f}): taking the region {dist[k]:.2f} m from it, not the strongest match")
            chosen = cands[k]
        else:
            print(f"[text] --near ({nx:.2f}, {ny:.2f}): no region within {rad:.2f} m (closest {dist[k]:.2f} m); taking the strongest match")
    # --pad-px: the words' mask is tight (it stops a few pixels inside the object's edge), and the planner then
    # believes the object and the bin are smaller than they are. Grow it by this many pixels, taking only pixels that
    # are not labelled yet, have depth, and sit within the region's own x-y extent (+0.03 m) and above its feet
    # (+0.02 m), so the table ring around the object does not join it. At 0.55 m one pixel is about 1.5 mm.
    pad = int(_arg("--pad-px", "0"))
    if pad > 0:
        ring = ndimage.binary_dilation(chosen, iterations=pad) & ~chosen & valid & (seg == 0)
        pts = xyz[chosen]
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        feet = float(np.percentile(pts[:, 2], 2))
        ok = ((xyz[..., 0] >= lo[0] - 0.03) & (xyz[..., 0] <= hi[0] + 0.03)
              & (xyz[..., 1] >= lo[1] - 0.03) & (xyz[..., 1] <= hi[1] + 0.03)
              & (xyz[..., 2] >= feet + 0.02) & (xyz[..., 2] <= hi[2] + 0.03))
        add = ring & ok
        print(f"[text] --pad-px {pad}: +{int(add.sum())} px on {int(chosen.sum())} px")
        chosen = chosen | add
    centre = xyz[chosen].mean(axis=0)

    new_id = int(max(meta["label_map"].values())) + 1
    seg[chosen] = new_id
    Image.fromarray(seg.astype(np.int32), mode="I").save(
        os.path.join(cap, "seg.png"))
    meta["label_map"][label] = new_id
    langs[label] = {"query": query, "on": on, "label": label,
                    "pixels": int(chosen.sum()),
                    "centre": [float(v) for v in centre],
                    "top": float(np.percentile(xyz[chosen][:, 2], 95)),
                    "bottom": float(np.percentile(xyz[chosen][:, 2], 5))}
    meta["language"] = langs[label]                          # the latest, for readers of one
    json.dump(meta, open(os.path.join(cap, "meta_data.json"), "w"), indent=2)

    # What it saw, for the record: the frame with the chosen pixels outlined.
    over = rgb.copy()
    over[chosen] = (0.4 * over[chosen] + 0.6 * np.array([0, 255, 255])).astype(np.uint8)
    Image.fromarray(over).save(os.path.join(cap, f"{label}_overlay.png"))
    print(f"FOUND {label} {int(chosen.sum())} "
          f"{centre[0]:.3f} {centre[1]:.3f} {centre[2]:.3f}")


if __name__ == "__main__":
    main()
