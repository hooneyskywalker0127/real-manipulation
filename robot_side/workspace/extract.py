import rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri='/workspace/bags/walker_20261201_170946_bcc4df93',storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/scan','/odom']))
S=[];O=[];last=-9;t0=None;lastodom=None
while r.has_next():
    tp,d,t=r.read_next()
    if t0 is None:t0=t
    if tp=='/odom':
        m=deserialize_message(d,Odometry);q=m.pose.pose.orientation
        lastodom=(m.pose.pose.position.x,m.pose.pose.position.y,np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
    elif tp=='/scan' and (t-t0)/1e9-last>=4 and lastodom:
        last=(t-t0)/1e9;m=deserialize_message(d,LaserScan);AM=m.angle_min;INC=m.angle_increment
        S.append(np.array(m.ranges,dtype=np.float32));O.append((last,)+lastodom)
np.savez('/workspace/scans_bag.npz',S=np.array(S),O=np.array(O),amin=AM,inc=INC)
print(len(S),'scans, dur',O[-1][0])
