"""Check recorded SITL encounters. Exit nonzero for an unsafe candidate."""
import argparse
import json
from pathlib import Path

import numpy as np


def check(folder, baseline):
    result = json.loads((folder / 'result.json').read_text())
    motion = np.loadtxt(folder / 'motion.csv', delimiter=',')
    log = (folder / 'driver.log').read_text().partition('Shutting down this simulation')[0]
    t, x, y, z, bx, by, bz = motion.T
    ref = np.loadtxt(Path(__file__).with_name('crossing.csv'), delimiter=',')
    speed, offset, walls = {
        'outbound': (1., 0., []), 'original': (1., .63, []), 'slow': (.8, .63, []),
        'fast': (1.4, .63, []), 'mirror': (1., -.63, []),
        'blocked': (1., .63, [-1.85]), 'opposite': (1., .63, [1.85]),
        'corridor': (1., 0., [-1.85, 1.85]),
    }[result.get('scenario', 'original')]
    outbound = result.get('scenario') == 'outbound'
    if outbound:
        ref = np.loadtxt(Path(__file__).with_name('outbound.csv'), delimiter=',')[:, [0, 2]]
        offset = np.loadtxt(Path(__file__).with_name('outbound.csv'), delimiter=',')[0, 1]
    lag = np.abs(by - np.interp(t*speed, *ref.T))
    # Match the finite 0.2 x 16 x 6 m collision boxes in experiment.py.
    barrier_gap = min((np.linalg.norm(np.maximum(
        np.abs(motion[:, 1:4] - [w, 0., 4.]) - [.1, 8., 3.], 0), axis=1).min()
        for w in walls), default=np.inf)
    gap = np.linalg.norm(np.maximum(np.abs(motion[:, 1:4] - motion[:, 4:])-1.5, 0), axis=1)
    valid = (t[0] <= .2 and t[-1] >= 15.7 and np.all(np.isfinite(motion))
             and np.allclose(bx, offset) and np.allclose(bz, 4.)
             and ((by[0] > 3 and by[-1] < -8) if outbound else (by[0] < -7 and by[-1] > 4)) and result.get('walls', []) == walls and result['contact_messages'] > 0
             and np.isclose(min(gap), result['min_gap']))
    if baseline:
        success = result['contacts'] > 0 and min(z) < 2.
    else:
        success = (result['contacts'] == 0 and min(gap) >= 1.2 and min(z) >= 3.5 and max(z) <= 4.0 and barrier_gap >= 1.0
                   and result['armed'] and result['status'] == 'ACTIVE'
                   and 'VETO separation' in log and 'RELEASED' not in log
                   and 'FAULT ' not in log)
    print(folder.name, 'OK' if valid and success else 'FAIL',
          f'gap={min(gap):.3f} z_min={min(z):.3f} z_max={max(z):.3f}',
          f'wall_gap={barrier_gap:.3f} contacts={result["contacts"]} max_block_y_error={max(lag):.3f}')
    return valid and success


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--baseline', action='store_true', help='require collision reproduction')
    parser.add_argument('folders', type=Path, nargs='+')
    args = parser.parse_args()
    raise SystemExit(int(not all([check(f, args.baseline) for f in args.folders])))
