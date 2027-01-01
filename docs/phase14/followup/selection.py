"""Select the tightest remaining known gaps. Use the unchanged corrected SITL runner."""
import csv
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'correction'))
import regression


def select():
    with (HERE.parent/'flight/results.csv').open() as stream:
        rows = [row for row in csv.DictReader(stream)
                if row['passed'] == 'True' and row['name'] not in regression.CASES]
    groups = []
    for setting in ('footpath', 'courtyard', 'delivery'):
        for positive in (False, True):
            subset = [row for row in rows if row['kind'] == setting and
                      (float(row['offset']) > 0) == positive]
            groups.append(sorted(subset, key=lambda r: (float(r['gap']), r['name']))[:3])
    return [group[rank]['name'] for rank in range(3) for group in groups]


if __name__ == '__main__':
    names = select()
    if len(set(names)) != 18 or names != (HERE/'order.txt').read_text().split():
        raise SystemExit('Input selection changed')
    if sys.argv[1:] == ['--sitl']:
        regression.CASES = names
        regression.main()
    elif len(sys.argv) == 1:
        print(*names)
    else:
        raise SystemExit('Use no arguments to inspect the cases, or --sitl in an isolated setup.')
