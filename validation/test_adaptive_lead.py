"""Offline checks of v9's extra lead envelope, using the same v8 mock."""
import math
import test_controller_mock as m
n=m.new(); m.state(n,0,1.57); m.marker(n,0,.35)
assert m.near(n.command_lead_limit(n.get_clock().now(),.35),.18)
for i in range(1,9):
    n.t=i*.1; m.state(n,0,1.57); m.marker(n,0,.35)
    if i<=5: assert m.near(n.command_lead_limit(n.get_clock().now(),.35),.18)
    if i==6: assert m.near(n.command_lead_limit(n.get_clock().now(),.35),.24)
assert m.near(n.command_lead_limit(n.get_clock().now(),.35),.30)
assert m.near(n.command_lead_limit(n.get_clock().now(),.25),.18)
assert m.near(n.command_lead_limit(n.get_clock().now(),.275),.24)
assert m.near(n.command_lead_limit(n.get_clock().now(),.30),.30)
n.t=.925; m.marker(n,0,.35)
assert m.near(n.command_lead_limit(n.get_clock().now(),.35),.24) # state age 125ms
n.t=.96; m.marker(n,0,.35)
assert m.near(n.command_lead_limit(n.get_clock().now(),.35),.18) # state age 160ms
m.state(n,0,1.57)
assert m.near(n.command_lead_limit(n.get_clock().now(),.35),.30)
n.t=1.12; m.state(n,0,1.57)
assert m.near(n.command_lead_limit(n.get_clock().now(),.35),.18) # old marker
m.marker(n,0,.35)
assert m.near(n.command_lead_limit(n.get_clock().now(),.35),.18) # reacquired
assert m.near(n.reacquire_scale(),.2)
for i in range(1,101):
    n.t=1.12+i*.03; m.state(n,0,1.57); m.marker(n,.15,.35)
    p=(n.q1_cmd,n.q2_cmd); n.control_loop()
    assert max(abs(n.q1_cmd-p[0]),abs(n.q2_cmd-p[1])) <= .070000001
    assert max(abs(n.q1_cmd),abs(n.q2_cmd-1.57)) <= .300000001
# Cap contraction respects original step increment rather than jumping.
assert m.near(n.limited_command(.30,1.,0.,-2.6,2.6,.18),.23)
assert m.near(n.limited_command(.50,1.,0.,-2.6,2.6,.18),.43)
print('PASS: startup/reacquisition, smooth expansion, near-depth protection, feedback age, marker age, normal cap, original step limit, cap contraction')
