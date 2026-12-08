import sys, json, numpy as np
sys.argv=["x"]; sys.path.insert(0,"/workspace/aiw/real-manipulation/tools"); sys.path.insert(0,"/workspace/aiw/GraspGenX"); sys.path.insert(0,"/workspace/aiw/GraspGenX/end2end")
from pathlib import Path
from PIL import Image
d=Path("/workspace/aiw/real-manipulation/work/aiw/real11/capture")
meta=json.loads((d/"meta_data.json").read_text()); K=np.array(meta["intrinsics"]); T=np.array(meta["camera_pose"])
dep=np.load(d/"depth.npy"); seg=np.array(Image.open(d/"seg.png"))
v,u=np.nonzero((dep>0)&np.isfinite(dep)); z=dep[v,u]
p=np.stack([(u-K[0,2])*z/K[0,0],(v-K[1,2])*z/K[1,1],z,np.ones_like(z)]); pts=(T@p)[:3].T
lm=meta["label_map"]; lab=seg[v,u]
print("labels",lm)
lang=lab==lm["obj_lang"]; c=pts[lang].mean(0); print("can centre",np.round(c,3),"z range",np.round(pts[lang][:,2].min(),3),np.round(pts[lang][:,2].max(),3))
rest=~lang & (lab!=lm.get("robot",-1))
r=np.linalg.norm(pts-c,axis=1)
for R in (0.06,0.09,0.12):
    m=rest&(r<R); zz=pts[m][:,2]
    print(f"R={R}: {m.sum()} scene pts; z min {zz.min():.3f} max {zz.max():.3f}" if m.any() else f"R={R}: 0")
    if m.any():
        h,e=np.histogram(zz,bins=[0.5,0.80,0.82,0.84,0.88,0.95,1.05,1.2]); print("  z hist",dict(zip([f"{a:.2f}" for a in e[:-1]],h)))
tab=np.median(pts[rest&(r<0.4)&(pts[:,2]<0.9)][:,2]); print("table z est",round(float(tab),3))
