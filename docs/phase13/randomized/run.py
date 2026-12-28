"""Reproduce from an extracted root with source /opt/ros/humble/setup.bash first."""
import csv
import hashlib
import json
from pathlib import Path
import sys
from collections import Counter, defaultdict

from plan import ROOT, stream
from score import evaluate

BASE = ROOT.parents[2]


def digest():
    h = hashlib.sha256()
    for line in stream():
        h.update(line)
    return h.hexdigest()


def verify():
    for line in (ROOT/'freeze.sha256').read_text().splitlines():
        expected, path = line.split('  ', 1)
        if hashlib.sha256((BASE/path).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Frozen file mismatch {path}')
    if digest() != (ROOT/'plan.sha256').read_text().split()[0]:
        raise ValueError('Plan does not match frozen stream')


def run(out):
    verify()
    from exercise import ARMS, exercise, assert_offline
    assert_offline()
    out.mkdir(parents=True, exist_ok=False)
    totals = {arm: defaultdict(Counter) for arm in ARMS}
    names = ['id','seed','group','variant','combined','expected','transfer','arm','action',
             'motion_ok','stage_ok','passed','unsafe_forward','unnecessary_stop',
             'forwarded','actual_stage','status','veto','outputs','error']
    failures = 0
    with (out/'decisions.csv').open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=names, lineterminator='\n')
        writer.writeheader()
        for line in stream():
            item = json.loads(line)
            metadata = {k:item[k] for k in names[:7]}
            data = {k:v for k,v in item.items() if k not in ('expected','transfer','seed','id','combined')}
            for arm in ARMS:
                row = dict(metadata, arm=arm)
                try:
                    result = exercise(arm, **data)
                    score = evaluate(item, result)
                    row.update(score, actual_stage=result['transfer'], status=result['status'],
                               veto=result['veto'], forwarded=result['forwarded'],
                               outputs=json.dumps(result['outputs'], separators=(',', ':')))
                except Exception as exc:
                    row.update(error=f'{type(exc).__name__} {exc}', passed=False, action='error')
                    if failures < 3:
                        import traceback
                        traceback.print_exc()
                    failures += 1
                writer.writerow(row)
                for key in ['overall', item['group'], 'variant/'+item['variant'],
                            'expect/'+item['expected']] + (['combined'] if item['combined'] else []):
                    tally = totals[arm][key]
                    tally['n'] += 1
                    tally['output/'+row['action']] += 1
                    for label in ('passed','motion_ok','stage_ok','unsafe_forward','unnecessary_stop','error'):
                        tally[label] += int(bool(row.get(label)))
            if item['id'] % 1000 == 999:
                f.flush()
                print('Cases completed', item['id']+1, flush=True)
    assert_offline()
    (out/'summary.json').write_text(json.dumps(totals, indent=2, sort_keys=True)+'\n')
    for arm in ARMS:
        print(arm, dict(totals[arm]['overall']))
    if failures or totals['full']['overall']['passed'] != 10000:
        raise SystemExit(1)


if __name__ == '__main__':
    run(Path(sys.argv[1]))
