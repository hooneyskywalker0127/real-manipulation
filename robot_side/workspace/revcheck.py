import json, numpy as np
t = json.load(open("/workspace/aiw/real-manipulation/work/aiw/real4/trajectory.json")); f = t["frames"]
q = np.array([x["joint_position"] for x in f]); ph = [x.get("phase") for x in f]
last = q[-1]; d = np.linalg.norm(q[:, :7] - last[:7], axis=1)
k = int(np.argmin(d[:-5])); print("nearest earlier frame to the last:", k, "dist %.4f" % d[k], "phase", ph[k], "gripper", round(q[k, 7], 3))
prev = None
for i, p in enumerate(ph):
    if p != prev: print("frame", i, "phase", p, "gripper", round(q[i, 7], 3)); prev = p
print("max joint change per frame in 0..%d: %.4f rad" % (k, np.abs(np.diff(q[:k+1, :7], axis=0)).max()))
