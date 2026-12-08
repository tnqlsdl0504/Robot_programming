"""Offline controller tests. No ROS, robot, motor or camera needed."""
import math, sys, types, importlib.util
from pathlib import Path
from types import SimpleNamespace as S
root=Path(__file__).resolve().parents[1]
def module(name, **attrs):
    m=types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name]=m
class Time:
    def __init__(self,t): self.t=t
    def __sub__(self,other): return S(nanoseconds=round((self.t-other.t)*1e9))
class Pub:
    def __init__(self): self.msgs=[]
    def publish(self,m): self.msgs.append(m)
class Node:
    def __init__(self,*args): self.params={}; self.t=0.
    def declare_parameter(self,k,v): self.params[k]=v
    def get_parameter(self,k): return S(value=self.params[k])
    def create_subscription(self,*a): return None
    def create_publisher(self,*a): return Pub()
    def create_timer(self,*a): return None
    def get_logger(self): return S(info=lambda *a:None)
    def get_clock(self): return S(now=lambda:Time(self.t))
module('rclpy'); module('rclpy.node',Node=Node)
for pkg,attrs in [('geometry_msgs',dict(PoseStamped=S)),('visualization_msgs',dict(Marker=S)),('nav_msgs',dict(Path=lambda:S(header=S(),poses=[]))),('twolink_msgs',dict(CMD=S,XYpos=S))]:
    module(pkg); module(pkg+'.msg',**attrs)
def load(path):
    spec=importlib.util.spec_from_file_location('controller',path); m=importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m.VisualServoControllerNode
C=load(root/'twolink_vs/twolink_vs/vs_controller_node.py')
def new(cls=C):
    n=cls(); n.publish_ee_path=lambda *a:None; n.publish_marker_viz=lambda *a:None
    return n
def state(n,q1,q2): n.state_callback(S(qpos1=q1,qpos2=q2))
def marker(n,x,z): n.marker_callback(S(pose=S(position=S(x=x,z=z))))
def near(a,b): return math.isclose(a,b,abs_tol=1e-9)
def run_tests():
    n=new(); n.control_loop(); assert not n.cmd_pub.msgs
    state(n,0,1.57); assert near(n.q2_cmd,1.57)
    marker(n,.05,.12); assert near(n.reacquire_scale(),.2)
    n.t=.1; marker(n,.05,.12); assert near(n.reacquire_scale(),.36)
    n.t=.15; n.control_loop(); assert near(n.reacquire_scale(),.36)
    for t in [.2,.3,.4,.5]: n.t=t; marker(n,.05,.12)
    assert near(n.reacquire_scale(),1.)
    n.t=.66; marker(n,.05,.12); assert near(n.reacquire_scale(),.2)
    # Normal stalled feedback: bounded target, no growth beyond the cap.
    for i in range(1,101):
        n.t=.66+i*.03; marker(n,.2,.12)
        prev=(n.q1_cmd,n.q2_cmd); n.control_loop()
        assert max(abs(n.q1_cmd),abs(n.q2_cmd-1.57))<=.180000001
        assert max(abs(n.q1_cmd-prev[0]),abs(n.q2_cmd-prev[1]))<=.070000001
    # Original timeout: last command held, no new IK update after timeout.
    prev=(n.q1_cmd,n.q2_cmd); n.t+=.51; n.control_loop(); assert prev==(n.q1_cmd,n.q2_cmd)
    # A sudden feedback discontinuity cannot satisfy both constraints immediately.
    assert near(n.limited_command(.5,1.,0.,-2.6,2.6),.43)
    assert near(n.limited_command(2.55,3.,2.55,-2.6,2.6),2.6)
    # Both directions and joint limits.
    for actual in [-2.59,-1,0,1,2.59]:
        for target in [-4.,-1.,0.,1.,4.]:
            p=actual
            for _ in range(8):
                q=n.limited_command(p,target,actual,-2.6,2.6)
                assert abs(q-p)<=.070000001 and abs(q-actual)<=.180000001 and -2.6<=q<=2.6
                p=q
    print('PASS: startup sync, ramp start/restore/reset/freeze, 100-cycle stalled-feedback cap, original timeout/hold, step limit, joint bounds, discontinuity recovery')
if __name__=='__main__': run_tests()
