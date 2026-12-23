"""Seeded callback tests, no flight dynamics or real operator."""
import random
from time import perf_counter_ns
import pytest
from geometry_msgs.msg import Twist
from mavros_msgs.msg import State
from std_msgs.msg import Bool
from test_supervisor import gate, observation, proposal

def sample(i):
    return random.Random(71221+i)

@pytest.mark.parametrize("i",range(30))
def test_dropout(gate,i,record_property):
    key = ('scan','heartbeat','pose','command','costmap','clock')[i%6]
    gate.on_command(proposal())
    delay = gate.deadlines[key]+sample(i).uniform(.001,.3)
    record_property('fault', key)
    record_property('age_s', delay)
    gate.receipts[key]-=delay
    gate.tick()
    assert gate.status=='FAULT stale '+key
    gate.touch(key)
    gate.on_command(proposal())
    gate.tick()
    assert gate.forwarded==1
    gate.out.publish.assert_called_with(Twist())

@pytest.mark.parametrize("brake,n",[(True,i) for i in range(20)]+[(False,i) for i in range(30)])
def test_beam(gate,brake,n,record_property):
    rng=sample(n+100*brake)
    distance=rng.uniform(.85,1.2) if brake else rng.uniform(5.,9.)
    v=rng.uniform(.8,1.)
    record_property('distance_m',distance)
    record_property('vx_mps',v)
    for j in range(10):
        scan=observation(distance+rng.uniform(-.02,.02))
        scan.header.stamp.nanosec=j+1
        gate.on_scan(scan)
        cmd=proposal(v)
        start=perf_counter_ns()
        gate.on_command(cmd)
        record_property('callback_ns',perf_counter_ns()-start)
        gate.out.publish.assert_called_with(Twist() if brake else cmd.twist)
    assert gate.forwarded==(0 if brake else 10)

@pytest.mark.parametrize("i",range(20))
def test_transfer(gate,i,record_property):
    yes=Bool(data=True)
    gate.on_takeover_request(yes)
    delay=sample(300+i).uniform(.01,.15)
    gate.wall.return_value+=delay
    record_property('delay_s',delay)
    if i%4!=0:
        gate.on_acknowledge(yes)
    assert not gate.manual_control_confirmed
    gate.out.publish.reset_mock()
    gate.on_command(proposal())
    gate.out.publish.assert_not_called()
    if i%4<2:
        gate.wall.return_value+=gate.handover_deadline_s+.1
        mode='GUIDED'
    else:
        mode='LOITER'
        if i%4==3:
            gate.rc_at=gate.wall()
            gate.rc_centered=True
    gate.on_state(State(connected=True,armed=True,mode=mode))
    gate.tick()
    assert gate.transfer==('MANUAL' if i%4==3 else 'FAILSAFE')
    assert bool(gate.manual_control_confirmed)==(i%4==3)
