"""Reconcile attempt records and generate a static, offline Phase 14 table."""
import argparse
import csv
import json
from collections import Counter, defaultdict
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
FLIGHT = HERE / 'flight'
GROUPS = ['footpath', 'courtyard', 'delivery']


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def results():
    plan = json.loads((FLIGHT / 'plan.json').read_text())
    attempts = json.loads((FLIGHT / 'results.json').read_text())['attempts']
    require(len(plan) == 500 and Counter(p['kind'] for p in plan) ==
            dict(zip(GROUPS, [167,167,166])), 'scenario mix')
    by_id = defaultdict(list)
    with (FLIGHT/'results.csv').open(newline='') as f:
        for obs, row in zip(attempts, csv.DictReader(f), strict=True):
            for field in ['name','kind','attempt','passed','gap','contacts','detail']:
                value = obs.get(field)
                require(row[field] == ('' if value is None else str(value)), f'CSV {field}')
            by_id[obs['name']].append(obs)
    require(list(by_id) == [f'p{i:03}' for i in range(500)], 'attempt coverage')
    final = []
    for i, p in enumerate(plan):
        group = by_id[p['name']]
        require(p['name'] == f'p{i:03}' and 1 <= len(group) <= 2, 'plan order')
        for number, item in enumerate(group, 1):
            require(item['attempt'] == number and all(item[k] == v for k,v in p.items()), p['name'])
            require(item['passed'] is None or type(item['passed']) is bool, 'invalid outcome')
        require(len(group) == 1 or group[0]['passed'] is None, 'retry of a scored attempt')
        final.append(group[-1])
    def metrics(group):
        rows = [x for x in final if group == 'all' or x['kind'] == group]
        scored = [x for x in rows if x['passed'] is not None]
        require(scored, 'no scored results')
        nearest = min(scored, key=lambda x:x['gap'])
        return dict(planned=len(rows), scored=len(scored), passed=sum(x['passed'] for x in scored),
                    failed=sum(not x['passed'] for x in scored), missing=len(rows)-len(scored),
                    first_passes=sum(x['passed'] and x['attempt']==1 for x in scored),
                    contacts=sum(x['contacts'] for x in scored), closest=nearest['name'],
                    minimum=nearest['gap'], median=median(x['gap'] for x in scored))
    return dict(groups={k:metrics(k) for k in ['all']+GROUPS}, attempts=len(attempts),
                incomplete_attempts=sum(x['passed'] is None for x in attempts),
                exceptions=[dict(name=x['name'],attempt=x['attempt'],passed=x['passed'],
                                 detail=x['detail']) for x in attempts if x['passed'] is not True])


def table(data):
    lines = ['| Scene | Planned | First passes | Final passes | Failed | Missing | Contacts | Closest origin gap | Median |',
             '|---|---:|---:|---:|---:|---:|---:|---|---:|']
    for name,m in data['groups'].items():
        lines.append(('| '+name.title()+' | {planned} | {first_passes} | {passed} | {failed} | {missing} | '
                      '{contacts} | {minimum:.3f} m ({closest}) | {median:.3f} m |').format(**m))
    lines += ['', f"{data['attempts']} attempts, including {data['incomplete_attempts']} incomplete attempts. "
              "A retry of an incomplete input is part of the same case. Only scored attempts have contact verdicts.",
              '', 'A case passes only when the recorded checker accepts it. The distance measures the drone origin '
              'to the moving box. It excludes rotor extent. These scenarios do not estimate population risk.',
              '', '[Full attempt ledger](flight/results.csv) · [Exceptions and summary](accounting.json)']
    return '\n'.join(lines)+'\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--check',action='store_true')
    args = parser.parse_args()
    data = results()
    for name,text in [('accounting.json',json.dumps(data,indent=2)+'\n'),
                      ('Results.md','# Phase 14 crossing results\n\n'+table(data))]:
        path = HERE / name
        if args.check:
            require(path.read_text()==text, 'stale '+name)
        else:
            path.write_text(text)
    print(data['groups']['all'])
