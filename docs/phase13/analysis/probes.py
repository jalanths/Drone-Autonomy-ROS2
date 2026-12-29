"""Six deterministic fault combinations, separate from the seeded experiment."""
from pathlib import Path
from unittest.mock import patch
import json
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / 'randomized'))
from run import verify
verify()
from exercise import Full, Sink, Node, current, State, Bool, proposal, assert_offline, np

SCENARIOS = {
    'approach_scan': ('Closing obstacle with a 250 ms old scan', 'stale scan', 'TAKEOVER_REQUESTED'),
    'blocked_link': ('Side and rear exits blocked with a 420 ms old heartbeat', 'stale heartbeat', 'TAKEOVER_REQUESTED'),
    'pose_takeover': ('Operator request followed by acknowledgment with stale pose', 'stale pose', 'TAKEOVER_ACKNOWLEDGED'),
    'invalid_scan': ('Overspeed proposal with stale scan', 'stale scan', 'TAKEOVER_REQUESTED'),
    'silence_sensor': ('No acknowledgment for 5.25 s after loss of scan', 'stale scan', 'FAILSAFE'),
    'clock_motion': ('Clock rolls back 0.2 s after a valid moving command', 'clock reset', 'TAKEOVER_REQUESTED'),
}


def exercise(key):
    now = 20.
    with patch.object(Node, '__init__', Sink.discard):
        node = Full()
    node.wall = lambda: now
    node.ros_ns = lambda: round(now*1e9)
    node.on_state(State(connected=True, armed=True, mode='GUIDED'))
    node.airborne = node.started = True
    node.phase, node.z = 'MISSION', 3.
    node.sensor_health['fusion']['ok'] = True
    node.safety_state = current.SafetyState.NORMAL
    node.receipts = dict.fromkeys(node.deadlines, now)
    node.clock_ns = node.ros_ns()
    node.points = np.array([[5., 0.]])
    if key in ('approach_scan', 'blocked_link'):
        face = np.array([[4., offset] for offset in np.linspace(-1.5,1.5,31)])
        node.tracks = [current.TrackedObstacle(np.array([4.,0.]),np.array([-1.2,0.]),
                        now,10,True,1.5,evidence=10,surface=face)]
        node.points = face
    prior = []
    if key == 'clock_motion':
        node.on_command(proposal([.6,0.], now, '', 0.))
        prior = list(node.out.outputs)
        node.out.outputs.clear()
        node.ros_ns = lambda: round((now-.2)*1e9)
    if key == 'blocked_link':
        node.points = np.vstack([node.points, [[0.,1.4],[0.,-1.4],[-1.4,0.]]])
        node.receipts['heartbeat'] -= .42
    if key == 'pose_takeover':
        node.on_takeover_request(Bool(data=True))
        node.receipts['pose'] -= .7
        node.on_acknowledge(Bool(data=True))
        node.out.outputs.clear()
    if key in ('invalid_scan','approach_scan','silence_sensor'):
        node.receipts['scan'] -= .25
    before = node.forwarded
    fault = 'overspeed' if key == 'invalid_scan' else ''
    node.on_command(proposal([.6,0.], now, fault, .3))
    node.tick()
    stages = [node.transfer]
    counts = [len(node.out.outputs)]
    if key == 'silence_sensor':
        now += 5.25
        node.receipts.update({k:now for k in node.deadlines if k!='scan'})
        node.tick()
        stages.append(node.transfer)
        counts.append(len(node.out.outputs)-counts[0])
    description, reason, expected = SCENARIOS[key]
    ok = (all(counts) and all(not any(v) for v in node.out.outputs)
          and node.forwarded == before and node.transfer == expected
          and node.fault == 'FAULT '+reason
          and (key != 'silence_sensor' or stages[0]=='TAKEOVER_REQUESTED')
          and (key != 'clock_motion' or (before==1 and prior==[(.6,0.,0.,0.,0.,0.)])))
    return dict(id=key, description=description, expected_fault=reason, expected_stage=expected,
                prior=prior, outputs=node.out.outputs, forwarded_after=node.forwarded-before,
                counts=counts, fault=node.fault, stages=stages, passed=ok)


if __name__ == '__main__':
    assert_offline()
    rows=[exercise(key) for key in SCENARIOS]
    assert_offline()
    print(json.dumps(rows,indent=2))
    sys.exit(0 if all(r['passed'] for r in rows) else 1)
