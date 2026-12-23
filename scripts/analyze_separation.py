"""Correlate supervisor events with the nearest moving box in the city logs."""
import re
import sys
from pathlib import Path
import numpy as np

for name in sys.argv[1:]:
    folder = Path(name)
    log = (folder / 'autonomy.log').read_text()
    rows = np.loadtxt(folder / 'positions.csv', delimiter=',')
    stamps = np.array([int(v)*1e-9 for v in re.findall(r']\D*(\d+) VETO separation ', log)])
    samples = rows[np.searchsorted(rows[:, 0], stamps).clip(max=len(rows)-1)]
    gaps = np.linalg.norm(np.maximum(np.abs(samples[:, 1:4][:, None] -
                         samples[:, 4:].reshape(-1, 4, 3)) - 1.5, 0.), axis=2).min(axis=1)
    print(name, 'separation events', len(stamps), 'all moving boxes beyond 8m',
          int((gaps > 8).sum()), 'median gap', np.median(gaps) if len(gaps) else None)
