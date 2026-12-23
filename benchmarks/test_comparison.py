"""Three-way, one-callback comparison. Simulated fixture. All outputs mocked."""
from pathlib import Path
from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from unittest.mock import patch, Mock
import numpy as np
import pytest
import rclpy
from std_msgs.msg import String
import test_supervisor as fixture
from test_phase2 import incoming, pose_at
from crossings import plan

loader=SourceFileLoader('previous',str(Path(__file__).parent/'reference/legacy.py.txt'))
previous=module_from_spec(spec_from_loader('previous',loader))
loader.exec_module(previous)

@pytest.mark.parametrize('case',plan(),ids=lambda c:c['name'])
def test_triplet(case,record_property):
    for arm in ('legacy','hold','full'):
        cls=previous.SafetySupervisor if arm=='legacy' else fixture.SafetySupervisor
        with patch.object(fixture,'SafetySupervisor',cls):
            session=fixture.gate.__wrapped__()
            node=next(session)
            try:
                assert isinstance(node.out.publish,Mock)
                node.on_heartbeat(String(data='RETRACE'))
                node.on_pose(pose_at(0.,0.))
                track=incoming()
                track.pos[1]=case['offset']
                track.vel[0]=-case['speed']
                track.surface=np.column_stack([np.full(31,4.),np.linspace(-1.5,1.5,31)+case['offset']])
                points=track.surface.tolist()+[[0.,w-np.sign(w)*.1] for w in case['walls']]
                node.points=np.array(points)
                if arm!='legacy':
                    node.tracks=[track]
                if arm=='hold':
                    node.crossing_response=Mock(return_value=None)
                node.out.publish.reset_mock()
                node.on_command(fixture.proposal(0.))
                node.out.publish.assert_called_once()
                v=node.out.publish.call_args.args[0].linear
                record_property(arm,f'{v.x},{v.y},{v.z}')
                assert (np.hypot(v.x,v.y)>0)==(arm=='full')
                assert v.z==0.
            finally:
                next(session,None)
