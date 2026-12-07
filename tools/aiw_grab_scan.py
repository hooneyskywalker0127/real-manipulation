# On the robot (container ai_worker): one merged /scan as a line of JSON, for tools/aiw_lidar_match.py on the PC.
import rclpy, json
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n=Node('grab'); out=[]
n.create_subscription(LaserScan,'/scan',lambda m: out.append(m),qos_profile_sensor_data)
while not out: rclpy.spin_once(n,timeout_sec=1)
m=out[0]
print(json.dumps(dict(frame=m.header.frame_id,amin=m.angle_min,inc=m.angle_increment,rmin=m.range_min,rmax=m.range_max,r=[None if x!=x or x==float('inf') else round(x,3) for x in m.ranges])))
