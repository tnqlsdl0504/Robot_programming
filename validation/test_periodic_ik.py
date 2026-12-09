import math
import test_controller_mock as m
n=m.new(); assert not n.periodic_ik
n.periodic_ik=True
for ref in [-7,-3.2,3.2,7]:
 for a in [-3.13,3.13,0.1]:
  b=n.nearest_equivalent(a,ref)
  assert abs(b-ref)<=math.pi+1e-12
  assert abs(math.sin(b)-math.sin(a))<1e-12
for q1 in [3.13,3.15,-3.13,-3.15,6.2,-6.2]:
 for q2 in [.8,-.8,5.4,-5.4]:
  x,y=n.forward_kinematics(q1,q2)
  a,b=n.inverse_kinematics(x,y,q1,q2)
  assert abs(a-q1)<1e-10 and abs(b-q2)<1e-10
print('PASS: periodic angle representation, IK continuity across ±pi and multiple turns; mock only')
