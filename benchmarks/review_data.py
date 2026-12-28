"""Rebuild or verify offline presentation data from the archived evidence."""
import argparse
import csv
import io
import json
from pathlib import Path
from zipfile import ZipFile

DOCS = Path(__file__).resolve().parents[1] / 'docs'


def read(name):
    return json.loads((DOCS / 'phase7' / name).read_text())


def trajectories():
    prior = {r['name']: r for r in read('campaign.json')['crossings']['Seeded crossings']}
    final = read('validation-crossings.json')['records']
    if [r['name'] for r in final] != [f'case{i:03}' for i in range(100)]:
        raise ValueError('Expected cases 000 through 099 in order')
    with ZipFile(DOCS / 'phase7/trajectories.zip') as archive:
        for r in final:
            name = r['name']
            with archive.open(name + '/motion.csv') as file:
                points = [[round(float(x), 3) for x in row]
                          for row in csv.reader(io.TextIOWrapper(file)) if row]
            yield [name[4:], r['kind'], r['min_gap'], prior[name]['min_gap'],
                   r['walls'], r['speed'], r['offset'], points[::5] + [points[-1]]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write', action='store_true', help='regenerate display copies')
    args = parser.parse_args()
    trials = read('handover/results.json')['attempts']
    if [(a['session'], a['trial']) for a in trials] != [(1, 1), (1, 2)] + [
            (2, n) for n in range(1, 10)]:
        raise ValueError('Unexpected handover sessions or trial order')
    for key, rows in [('records', list(trajectories())), ('handovers', trials)]:
        path = DOCS / 'phase8' / (key + '.js')
        data = json.dumps(rows, separators=(',', ':'), allow_nan=False)
        # Keep generated data safe to embed in a standalone HTML script.
        expected = 'const ' + key + '=' + data.replace('<', r'\u003c') + ';\n'
        if args.write:
            path.write_text(expected)
        elif path.read_text() != expected:
            raise SystemExit(f'{path.name} differs from archived evidence')
        print(f'{path.name} matches {len(rows)} archived records')


if __name__ == '__main__':
    main()
