"""Pair frozen hover proposals with supervised decisions. No FCU or actuator."""
import numpy as np
import pytest
from std_msgs.msg import String
from test_phase2 import gate,incoming,proposal
from crossings import plan

@pytest.mark.parametrize('case',plan(),ids=lambda case:case['name'])
def test_pair(gate,case,record_property):
    gate.on_heartbeat(String(data='RETRACE'))
    moving=incoming()
    moving.pos[1]=case['offset']
    moving.vel[0]=-case['speed']
    moving.surface=np.column_stack([np.full(31,4.),np.linspace(-1.5,1.5,31)+case['offset']])
    gate.tracks=[moving]
    if case['walls']:
        gate.points=np.array([[0.,w-np.sign(w)*.1] for w in case['walls']])
    request=proposal(0.)
    gate.on_command(request)
    out=gate.out.publish.call_args.args[0]
    vx,vy=out.linear.x,out.linear.y
    record_property('proposal_x',0.)
    record_property('proposal_y',0.)
    record_property('output_x',vx)
    record_property('output_y',vy)
    record_property('status',gate.status)
    assert gate.status=='VETO separation'
    assert 0 < np.hypot(vx,vy) <= gate.limits[0]
    assert out.linear.z==0.
    # Project two seconds toward each inner wall face, retaining the 1 m gate.
    for w in case["walls"]:
        assert abs(w)-.1-max(0.,np.sign(w)*vy*2.) >= 1.0
        assert vy*np.sign(w) <= np.finfo(float).eps

@pytest.mark.parametrize('i',range(10))
def test_reversal(gate,i):
    target=incoming()
    gate.tracks=[target]
    assert gate.crossing_response().linear.y<0
    gate.ros_ns.return_value+=50000000
    target.t+=.05
    target.vel[0]=i/10
    assert gate.crossing_response() is None

@pytest.mark.parametrize('i',range(10))
def test_other_mover(gate,i):
    other=incoming()
    other.pos=np.array([1.5,-1.3-.04*i])
    gate.tracks=[incoming(),other]
    assert not gate.clear_escape(np.array([0.,-1.]),gate.tracks[0],.95)
