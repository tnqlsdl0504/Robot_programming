import sys, types, importlib.util, time
import cv2, numpy as np
from pathlib import Path
from types import SimpleNamespace as S
root=Path(__file__).resolve().parents[1]
def mod(name,**d):
 m=types.ModuleType(name);m.__dict__.update(d);sys.modules[name]=m;return m
class Pub:
 def __init__(self): self.msgs=[]
 def publish(self,m):self.msgs.append(m)
 def get_subscription_count(self):return 1
class Node:
 def __init__(self,*a):self.params={}
 def declare_parameter(self,k,v):self.params[k]=v
 def get_parameter(self,k):return S(value=self.params[k])
 def create_subscription(self,*a):return None
 def create_publisher(self,*a):return Pub()
 def get_logger(self):return S(info=lambda *a:None)
class Pose:
 def __init__(self):self.pose=S(position=S(),orientation=S());self.header=None
class CvBridgeError(Exception):pass
class Bridge:
 def imgmsg_to_cv2(self,m,**kw):
  if m.frame is None:raise CvBridgeError('mock invalid frame')
  return m.frame.copy()
 def cv2_to_imgmsg(self,f,**kw):return S(frame=f,header=None)
mod('rclpy');mod('rclpy.node',Node=Node);mod('rclpy.qos',QoSProfile=lambda **kw:kw,ReliabilityPolicy=S(BEST_EFFORT=1,RELIABLE=2),HistoryPolicy=S(KEEP_LAST=1));mod('sensor_msgs');mod('sensor_msgs.msg',Image=S,CameraInfo=S);mod('geometry_msgs');mod('geometry_msgs.msg',PoseStamped=Pose);mod('cv_bridge',CvBridge=Bridge,CvBridgeError=CvBridgeError)
spec=importlib.util.spec_from_file_location('vision',root/'twolink_vs/twolink_vs/vs_aruco_node.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
n=m.VisualServoArucoNode();assert n.alpha==.6
n.camera_info_callback(S(k=[600,0,320,0,600,240,0,0,1],d=[0]*5));assert n.camera_matrix[0,0]==600
frame=np.full((480,640),255,np.uint8); marker=cv2.aruco.generateImageMarker(n.aruco_dict,0,100);frame[190:290,270:370]=marker;frame=cv2.cvtColor(frame,cv2.COLOR_GRAY2BGR)
img=lambda f:S(frame=f,header=S(stamp=0,frame_id='camera_color_optical_frame'))
n.image_callback(img(frame));assert len(n.pose_pub.msgs)==1; assert .3<n.pose_pub.msgs[-1].pose.position.z<.5
old=n.filtered_tvec.copy();n.image_callback(img(np.full_like(frame,255)));assert len(n.pose_pub.msgs)==1;assert n.filtered_tvec is None
n.image_callback(img(None));assert len(n.pose_pub.msgs)==1;assert n.filtered_tvec is None
# Different range on reacquisition: must equal fresh pose, not previous EMA.
frame2=np.full((480,640),255,np.uint8)
frame2[200:280,280:360]=cv2.aruco.generateImageMarker(n.aruco_dict,0,80)
frame2=cv2.cvtColor(frame2,cv2.COLOR_GRAY2BGR)
assert n.filtered_tvec is None
n.image_callback(img(frame2));assert len(n.pose_pub.msgs)==2
assert n.pose_pub.msgs[-1].pose.position.z > .42
assert not np.allclose(old,n.filtered_tvec)
# Independent estimate of same fresh pose.
cs,ids,_=n.detector.detectMarkers(cv2.cvtColor(frame2,cv2.COLOR_BGR2GRAY)) if n.detector is not None else cv2.aruco.detectMarkers(cv2.cvtColor(frame2,cv2.COLOR_BGR2GRAY),n.aruco_dict,parameters=n.aruco_params)
_,fresh,_=n.estimate_pose(cs[0][0]);assert np.allclose(n.filtered_tvec,fresh.flatten())
n.image_callback(img(frame));assert len(n.pose_pub.msgs)==3
orig=cv2.solvePnP
try:
 def fail(*a,**kw):raise cv2.error('mock')
 cv2.solvePnP=fail;n.image_callback(img(frame));assert len(n.pose_pub.msgs)==3;assert n.filtered_tvec is None
finally:cv2.solvePnP=orig
n.image_callback(img(frame));assert len(n.pose_pub.msgs)==4
print('PASS: default EMA, original calibration, synthetic marker pose, no fabricated pose on loss, EMA reset on missed detection, bridge error recovery, consecutive detection, PnP error recovery, normal frame after exception')

# Reset must also occur when debug output is disabled.
n.image_pub.get_subscription_count=lambda:0
n.image_callback(img(np.full_like(frame,255)));assert n.filtered_tvec is None;assert len(n.pose_pub.msgs)==4
n.image_callback(img(frame2));assert len(n.pose_pub.msgs)==5;assert np.allclose(n.filtered_tvec,fresh.flatten())
print('PASS: reset independent of debug subscriber; fresh pose on reacquisition')
