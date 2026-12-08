import sys
p=sys.argv[1]; s=open(p).read()
a="        verts, faces = pc_mesh.get_mesh_data()\n        scene_model.setdefault(\"mesh\", {})[\"observed_scene\"] = {"
b=("        verts, faces = pc_mesh.get_mesh_data()\n"
   "        # Mesh.from_pointcloud winds its quads inward; Warp's inside/outside test then calls free space \"inside\"\n"
   "        # (verified 2026-11-24: floor+walls cloud, free-space points sign -1). Reverse each triangle.\n"
   "        _f = np.asarray(faces)\n"
   "        faces = _f.reshape(-1, 3)[:, ::-1].reshape(_f.shape).copy()\n"
   "        scene_model.setdefault(\"mesh\", {})[\"observed_scene\"] = {")
assert s.count(a)==1, s.count(a)
open(p,'w').write(s.replace(a,b)); print("patched",p)
