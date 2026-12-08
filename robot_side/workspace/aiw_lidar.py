import rclpy, numpy as np, time
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
rclpy.init(); n=Node('chk'); got={}
def mk(t):
    def cb(m):
        got.setdefault(t,[]).append((time.time(),m))
    return cb
for t in ['/scan_left','/scan_right','/scan']:
    from rclpy.qos import qos_profile_sensor_data as Q; n.create_subscription(LaserScan,t,mk(t),Q)
t0=time.time()
while time.time()-t0<8: rclpy.spin_once(n,timeout_sec=0.1)
for t in ['/scan_left','/scan_right','/scan']:
    L=got.get(t,[])
    if not L: print(t,'NO MESSAGES'); continue
    ts=[a for a,_ in L]; m=L[-1][1]; r=np.array(m.ranges); ok=np.isfinite(r)&(r>m.range_min)&(r<m.range_max)
    print(t,'n=',len(L),'hz=%.1f'%((len(L)-1)/(ts[-1]-ts[0]) if len(L)>1 else 0),'frame',m.header.frame_id,'pts',len(r),'valid %.0f%%'%(100*ok.mean()),
      'range %.2f..%.2f'%(r[ok].min() if ok.any() else -1, r[ok].max() if ok.any() else -1),'fov %.0f deg'%np.degrees(m.angle_max-m.angle_min))
