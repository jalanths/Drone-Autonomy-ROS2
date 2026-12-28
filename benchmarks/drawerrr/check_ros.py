"""Compare exported math against installed ROS supervisor methods without starting nodes."""
from collections import Counter
from itertools import product
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from drone_autonomy.safety_supervisor import SafetySupervisor
from kernel import Geometry


class Original:
    conflict = SafetySupervisor.conflict
    assess_predictive_risk = SafetySupervisor.assess_predictive_risk
    evaluate_safety = SafetySupervisor.evaluate_safety


def compare():
    root = Path(__file__).resolve().parents[2]
    params = yaml.safe_load((root / 'src/drone_autonomy/config/safety.yaml').read_text())
    p = params['safety_supervisor']['ros__parameters']
    results = Counter()
    for distance, lateral, velocity, yaw, height, proposal in product(
            (.7, 1., 1.3, 3., 8.), (0., 1., 3.), (-2., 0., 1., 6.),
            (0., np.pi/2), (2., p['ceiling']),
            ((0., 0., 0.), (1., 0., 0.), (-1., 0., 0.), (0., 1., 0.), (0., 0., .4))):
        decisions = []
        for model in (Original(), Geometry()):
            for key in ('ceiling', 'track_min_speed', 'track_max_speed', 'cpa_horizon_s',
                        'cpa_miss_distance', 'vehicle_radius'):
                setattr(model, key, p[key])
            model.xy, model.z, model.yaw = np.zeros(2), height, yaw
            model.radius, model.horizon = p['clearance'], p['projection_s']
            model.points = np.array([[distance, lateral]])
            model.tracks = [SimpleNamespace(pos=model.points[0], vel=np.array([velocity, 0.]),
                                            radius=.15, confirmed=True)]
            model.metrics = {'predicted_threats': 0}
            decisions.append((model.evaluate_safety(*proposal), model.metrics))
        if decisions[0] != decisions[1]:
            raise ValueError((distance, lateral, velocity, yaw, height, proposal, decisions))
        results[decisions[0][0][1] or 'clear'] += 1
    print(sum(results.values()), 'geometry comparisons matched', dict(sorted(results.items())))


if __name__ == '__main__':
    compare()
