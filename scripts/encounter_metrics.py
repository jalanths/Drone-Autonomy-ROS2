"""Measure independent Gazebo box gaps and match interventions by simulation time."""
import json
from pathlib import Path
import re
import sys

import numpy as np


def measure(folder):
    rows = np.loadtxt(folder / 'positions.csv', delimiter=',', ndmin=2)
    t = rows[:, 0]
    if rows.shape[1] != 16 or (np.diff(t) < 0).any() or not np.isfinite(rows).all():
        raise ValueError('Invalid time or geometry')
    log = (folder / 'autonomy.log').read_text().split('MISSION COMPLETE')[0]
    boxes = rows[:, 4:].reshape(-1, 4, 3)
    gaps = np.linalg.norm(np.maximum(abs(rows[:, 1:4, None]-boxes.transpose(0, 2, 1))-1.5, 0), axis=1)
    stamps = np.array([int(v)*1e-9 for v in re.findall(r'\]: (\d+) VETO separation ', log)])
    idx = np.searchsorted(t, stamps).clip(max=len(t)-1)
    matched = np.abs(t[idx]-stamps) <= .15
    nearest = gaps[idx[matched]].min(axis=1)
    i = int(gaps[:, 2].argmin())
    return dict(trial=folder.name, block2_nearest_s=t[i], block2_gap_m=gaps[i, 2],
                vehicle_xyz=rows[i, 1:4].tolist(), block2_xyz=boxes[i, 2].tolist(),
                separation_entries=len(idx), unmatched=int(sum(~matched)),
                beyond_8m=int(sum(nearest > 8)),
                mission_brakes=sum('mission_avoidance_node' in line and 'EMERGENCY BRAKE' in line
                                   for line in log.splitlines()),
                supervisor_brakes=sum('safety_supervisor' in line and 'EMERGENCY BRAKE' in line
                                      for line in log.splitlines()))


if __name__ == '__main__':
    print(json.dumps([measure(Path(p)) for p in sys.argv[1:]], indent=2))
