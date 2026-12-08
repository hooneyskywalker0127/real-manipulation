import rclpy,time
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init(); n=Node('js'); m=[]
n.create_subscription(JointState,'/joint_states',lambda x:m.append(x),10)
t=time.time()
while not m and time.time()-t<8: rclpy.spin_once(n,timeout_sec=0.2)
for a,b in zip(m[0].name,m[0].position):
    if "arm_r" in a or "gripper_r" in a or "head" in a or "lift" in a: print(a, round(b,3), 'rad', round(b*57.2958,1),'deg')
