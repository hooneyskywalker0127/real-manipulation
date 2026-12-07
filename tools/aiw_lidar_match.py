# One /scan (JSON from tools/aiw_grab_scan.py) matched to maps/aiw_261202/map_glim: prints POSE x y yaw_deg score.
# Read-only. Score >= 0.85 was a good match on 12/02 and 12/04.
import json, numpy as np, yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
M='/home/sehoon/Documents/GitHub/real-manipulation/maps/aiw_261202/map_glim.yaml'
y=yaml.safe_load(open(M)); res=y['resolution']; ox,oy=y['origin'][:2]
img=np.array(Image.open(M.replace('map_glim.yaml',y['image']).replace('.yaml','')) if False else Image.open('/home/sehoon/Documents/GitHub/real-manipulation/maps/aiw_261202/'+y['image']).convert('L'))
occ=img<100; free=img>230
H,W=img.shape
dt=distance_transform_edt(~occ)*res            # m to nearest wall; row 0 = top
import sys
s=json.load(open(sys.argv[1])); 
r=np.array([np.nan if v is None else v for v in s['r']]); a=s['amin']+np.arange(len(r))*s['inc']
ok=np.isfinite(r)&(r>0.3)&(r<8); r,a=r[ok],a[ok]
idx=np.linspace(0,len(r)-1,min(150,len(r))).astype(int); r,a=r[idx],a[idx]
px=r*np.cos(a); py=r*np.sin(a)
def score(x,yy,th):
    c,s_=np.cos(th),np.sin(th)
    gx=x+c*px-s_*py; gy=yy+s_*px+c*py
    col=((gx-ox)/res).astype(int); row=(H-1-((gy-oy)/res)).astype(int)
    v=(col>=0)&(col<W)&(row>=0)&(row<H)
    if v.sum()<len(px)*0.8: return -1
    d=dt[row[v],col[v]]; return np.mean(np.exp(-(d/0.08)**2))*v.mean()
fr=np.argwhere(free); fr=fr[::4]   # 0.2 m grid-ish
best=[]
for (rw,cl) in fr:
    x=ox+(cl+.5)*res; yy=oy+(H-1-rw+.5)*res
    for th in np.deg2rad(np.arange(0,360,6)):
        best.append((score(x,yy,th),x,yy,th))
best.sort(reverse=True); top=best[:15]
# refine top
out=[]
for sc,x,yy,th in top[:8]:
    b=(sc,x,yy,th)
    for st,sa in ((0.1,np.deg2rad(3)),(0.04,np.deg2rad(1))):
        for _ in range(3):
            for dx in (-st,0,st):
                for dy in (-st,0,st):
                    for dth in (-sa,0,sa):
                        c=score(b[1]+dx,b[2]+dy,b[3]+dth)
                        if c>b[0]: b=(c,b[1]+dx,b[2]+dy,b[3]+dth)
    out.append(b)
out.sort(reverse=True)
b=out[0]; print('POSE %.3f %.3f %.2f %.3f'%(b[1],b[2],(np.rad2deg(b[3])+180)%360-180,b[0]))   # x y yaw_deg score
