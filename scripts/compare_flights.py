#!/usr/bin/env python3
"""Compare headless trials with the Phase 0 Gazebo observer CSV format."""
import argparse
import json
from pathlib import Path
import re

import numpy as np


def measure(directory):
    log = (directory / 'autonomy.log').read_text()
    data = np.loadtxt(directory / 'positions.csv', delimiter=',', ndmin=2)
    if data.shape[1] != 16 or not np.isfinite(data).all() or len(data) < 2:
        raise ValueError(f'{directory}: expected time and five finite XYZ triples')
    if np.any(np.diff(data[:, 0]) < 0):
        raise ValueError(f'{directory}: simulation clock moved backwards')
    p = data[:, 1:4]
    boxes = data[:, 4:].reshape(-1, 4, 3)
    # World uses axis-aligned 3 m cubes. These are point-to-box distances.
    gaps = np.linalg.norm(np.maximum(abs(p[:, None] - boxes) - 1.5, 0), axis=2)
    duration = re.search(r'Duration\s*:\s*(\d+) s', log)
    complete = 'MISSION COMPLETE' in log
    return {
        'trial': directory.name,
        'controller_complete': complete,
        'waypoints': sorted(set(map(int, re.findall(r'WAYPOINT (\d+)/6 REACHED', log)))),
        'duration_s': int(duration[1]) if duration else None,
        'samples': len(p),
        'peak_z_m': float(p[:, 2].max()),
        'xy_path_m': float(np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).sum()),
        'final_offset_m': float(np.linalg.norm(p[-1, :2]-p[0, :2])) if complete else None,
        'final_z_m': float(p[-1, 2]),
        'moving_block_origin_gaps_m': gaps.min(axis=0).tolist(),
        'log_counts': {key: log.count(key) for key in (
            'EMERGENCY BRAKE', 'PREDICTED INTERCEPT', 'BACK-OFF',
            'PROXIMITY-HOLD', 'SAFETY HOLD', 'SURFACE CONTACT')},
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    print(json.dumps([measure(path) for path in parser.parse_args().runs], indent=2))
