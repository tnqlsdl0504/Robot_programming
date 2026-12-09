"""Mock-only: no rclpy runtime, no serial device, no motor commands."""
import importlib.util, sys, types, threading, struct
from pathlib import Path
from types import SimpleNamespace as S

def mod(name, **attrs):
    m=types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name]=m
mod('rclpy'); mod('rclpy.node',Node=object)
mod('rcl_interfaces'); mod('rcl_interfaces.msg',ParameterDescriptor=S)
mod('twolink_msgs'); mod('twolink_msgs.msg',XYpos=S,CMD=S)
mod('serial')
root=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('serial_feedback',root/'serial_feedback_v11.py')
m=importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
class Clock:
    t=0.0
    def monotonic(self): return self.t
clock=Clock(); m.time=clock
class Guard:
    def __init__(self): self.pending=0; self.fail=False
    def trigger(self):
        if self.fail: raise RuntimeError('mock failure')
        self.pending+=1
class Pub:
    def __init__(self): self.msgs=[]
    def publish(self,msg): self.msgs.append(msg)
def node():
    n=m.SerialSubscriber.__new__(m.SerialSubscriber)
    n.state_lock=threading.Lock(); n.stop_event=threading.Event(); n.feedback_guard=Guard(); n.guard_error_reported=False
    n.pending_request=None; n.pending_request_time=0.; n.last_state=None; n.rx_packets=0; n.last_published_packet=0; n.last_packet_time=None
    n.last_board_diagnostic=None; n.last_board_diagnostic_time=None; n.board_diagnostics=True; n.next_diagnostic_time=999.
    n.publish_delay_count=0; n.publish_delay_total=0.; n.publish_delay_max=0.; n.pub_robot_state=Pub()
    n.command_received=True; n.xdes=.1; n.ydes=.2; n.q1des=.3; n.q2des=.4
    n.writes=[]; n.ser=S(write=n.writes.append)
    n.get_logger=lambda:S(debug=lambda *a:None,warning=lambda *a:None,error=lambda *a:None)
    return n
def reply(n,vals,typ=b'R'):
    n.pending_request=typ; n.handle_response(struct.pack('<8f',*vals))
vals=(1.,2.,3.,4.,.5,.75,7.,8.)
n=node(); clock.t=.035; reply(n,vals)
assert n.feedback_guard.pending==1 and not n.pub_robot_state.msgs
clock.t=.036; n.publish_latest_state(); assert len(n.pub_robot_state.msgs)==1
assert n.pub_robot_state.msgs[0].qpos1==.5 and n.pub_robot_state.msgs[0].qpos2==.75
assert n.pub_robot_state.msgs[0].qvel1==7.
assert abs(n.publish_delay_max-.001)<1e-9
clock.t=.1; n.tx_and_publish(); assert len(n.pub_robot_state.msgs)==1
assert n.writes==[b'J'+struct.pack('<8f',.1,.2,0.,0.,.3,.4,0.,0.)+b'R']
clock.t=.11; reply(n,(12345.,ord('J')+768,0.,0.,0.,0.,0.,0.),b'D')
assert n.feedback_guard.pending==1 and n.rx_packets==1
reply(n,(float('nan'),*vals[1:])); reply(n,(12345.,*vals[1:]))
assert n.feedback_guard.pending==1 and n.rx_packets==1
n.feedback_guard.fail=True; clock.t=.135; reply(n,vals); assert n.guard_error_reported and n.rx_packets==2
clock.t=.2; n.tx_and_publish(); assert len(n.pub_robot_state.msgs)==2
assert abs(n.publish_delay_max-.065)<1e-9
n.publish_latest_state(); assert len(n.pub_robot_state.msgs)==2
# Guard notifications can coalesce; publish latest exactly once, as v10 did.
n.feedback_guard.fail=False; clock.t=.22; reply(n,vals); clock.t=.23; reply(n,(1.,2.,3.,4.,.75,.5,7.,8.)); n.publish_latest_state(); n.publish_latest_state()
assert len(n.pub_robot_state.msgs)==3 and n.pub_robot_state.msgs[-1].qpos1==.75
# No additional TX from RX or guard. Original retry cadence and request type.
n=node(); clock.t=0.; n.tx_and_publish(); clock.t=.1; n.tx_and_publish(); clock.t=.49; n.tx_and_publish(); assert len(n.writes)==1
clock.t=.5; n.tx_and_publish(); assert len(n.writes)==2 and n.writes[0]==n.writes[1]
# Stopped callback does not publish.
n=node(); reply(n,vals); n.stop_event.set(); n.publish_latest_state(); assert not n.pub_robot_state.msgs
print('PASS: valid R event, executor-only publish, duplicate suppression, D/NaN rejection, guard failure timer fallback, latest state coalescing, identical command bytes, 500ms retry, shutdown')
