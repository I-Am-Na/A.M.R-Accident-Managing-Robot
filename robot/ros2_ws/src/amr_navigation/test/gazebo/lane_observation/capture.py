import rclpy,numpy as np,os
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from pathlib import Path
assert os.environ['POINT_ISOLATED']=='1' and os.environ['ROS_DOMAIN_ID']=='81'
rclpy.init()
n=rclpy.create_node('rgb_monitor')
last=-1
def get(m):
 global last
 t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 if t-last<.399:return
 last=t
 im=np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,3)
 np.savez('/tmp/next.npz',x=im[:,:,::-1] if m.encoding=='rgb8' else im,t=t)
 os.replace('/tmp/next.npz','/tmp/front.npz')
n.create_subscription(Image,'/robot3/rgbd_camera/image',get,qos_profile_sensor_data)
while not (Path(os.environ['TEST_DIR'])/'end').exists():rclpy.spin_once(n,timeout_sec=.2)
