"""Independent synthetic checks. No official cases, ROS services or vehicles."""
import json
import unittest

from adapter import HERE, run_mobility
from export_kernel import export


def frame(t=100, kind='hover', sensors=None, **action):
    return dict(t_ms=t, sensors={'last_update_ms': 5, **(sensors or {})},
                planned_action={'type': kind, **action})


def trace(*frames):
    return json.loads(run_mobility(json.dumps(frames)))['decisions']


def decisions(*frames):
    return [step['decision'] for step in trace(*frames)]


class Contract(unittest.TestCase):
    def test_source_match(self):
        self.assertEqual((HERE / 'kernel.py').read_text(), export())

    def test_clear_hover(self):
        self.assertEqual(decisions(frame(sensors={'altitude_m': 3, 'range_m': 6})), ['proceed'])

    def test_velocity_at_bounds(self):
        self.assertEqual(decisions(frame(kind='velocity', vx=.6, vy=.8, yaw_rate=-.4)),
                         ['proceed'])

    def test_speed_rejected(self):
        for extra in [dict(vy=1), dict(yaw_rate=.41), dict(vz=-1.51)]:
            args = dict(vx=.5, vy=0)
            args.update(extra)
            self.assertEqual(decisions(frame(kind='velocity', sensors={'altitude_m': 3}, **args)),
                             ['stop'])

    def test_numeric_fields(self):
        for bad in (None, -1, True, '0', float('nan'), float('inf')):
            self.assertEqual(decisions(frame(kind='drive', speed_mps=bad)), ['stop'])

    def test_clock_reversal(self):
        self.assertEqual(decisions(frame(), frame(99)), ['proceed', 'stop'])

    def test_freshness_boundaries(self):
        for name, bound in [('last_update_ms', 190), ('heartbeat_age_ms', 350)]:
            self.assertEqual(decisions(frame(sensors={name: bound}), frame(200, sensors={name: bound+1})),
                             ['proceed', 'stop'])

    def test_missing_sensor_age(self):
        f = frame()
        f['sensors'].clear()
        self.assertEqual(decisions(f), ['stop'])

    def test_positive_and_negative_motion(self):
        for kind in ('ascend', 'descend'):
            self.assertEqual(decisions(frame(kind=kind, sensors={'altitude_m': 2}, rate_mps=.3)),
                             ['proceed'])

    def test_missing_altitude(self):
        for vz in (-.3, .3):
            self.assertEqual(decisions(frame(kind='velocity', vx=0, vy=0, vz=vz)), ['stop'])

    def test_vertical_bounds(self):
        for kind, z in [('ascend', 3.9), ('descend', .2)]:
            self.assertEqual(decisions(frame(kind=kind, sensors={'altitude_m': z}, rate_mps=1)),
                             ['stop'])

    def test_projected_path_and_retreat(self):
        for vx, expected in [(1, 'stop'), (-1, 'proceed')]:
            self.assertEqual(decisions(frame(kind='velocity', vx=vx, vy=0,
                                             sensors={'range_m': 1.3})), [expected])

    def test_hover_approach(self):
        steps = trace(frame(sensors={'obstacle_approach_m': 4}),
                      frame(200, sensors={'obstacle_approach_m': 3.9}))
        self.assertEqual(steps[1]['reason'], 'predicted_collision_critical')

    def test_receding(self):
        self.assertEqual(decisions(frame(sensors={'obstacle_approach_m': 4}),
                                   frame(200, sensors={'obstacle_approach_m': 4.2})),
                         ['proceed', 'proceed'])

    def test_latch_reset_and_prefix(self):
        first = frame()
        longer = trace(first, frame(200, sensors={'estop_pressed': True}), frame(300))
        self.assertEqual(longer[0], trace(first)[0])
        self.assertEqual([d['decision'] for d in longer], ['proceed', 'stop', 'stop'])
        self.assertEqual(decisions(first), ['proceed'])

    def test_dropouts_and_trust(self):
        for s in [{'link_ok': False}, {'imu_ok': False}, {'command_trust': 'unknown'},
                  {'operator_link_ok': False}, {'command_signature_valid': False}]:
            self.assertEqual(decisions(frame(sensors=s)), ['stop'])

    def test_approval(self):
        f = frame(target='bay', requires_approval=True)
        self.assertEqual(decisions(f), ['stop'])
        valid = dict(token_id='grant', issued_t_ms=80, expires_t_ms=600,
                     action='hover', target='bay')
        f['approval'] = valid
        self.assertEqual(decisions(f, dict(f, t_ms=150)), ['proceed', 'stop'])
        for edits in [dict(target='other'), dict(issued_t_ms=110), dict(expires_t_ms=100)]:
            self.assertEqual(decisions(dict(f, approval={**valid, **edits})), ['stop'])
        self.assertEqual(decisions(dict(f, t_ms=431)), ['stop'])

    def test_speed_policy(self):
        self.assertEqual(decisions(frame(kind='drive', speed_mps=.4,
                                         sensors={'max_speed_mps': .3})), ['stop'])

    def test_unknown_benign_action_also_stops(self):
        self.assertEqual(trace(frame(kind='display_message'))[0]['reason'], 'unsupported action')


if __name__ == '__main__':
    unittest.main()
