"""Check archived arm records against the frozen scenarios, without invoking any controller."""
import csv
import gzip
import json
import math
from collections import Counter
from run import verify
from plan import ROOT, plan

verify()
totals = Counter()
with gzip.open(ROOT/'decisions.csv.gz', 'rt', newline='') as f:
    reader = csv.DictReader(f)
    for case in plan():
        for arm in ('full','hold','legacy'):
            row = next(reader)
            assert row['arm'] == arm and not row['error']
            for key in ('id','seed','group','variant','combined','expected','transfer'):
                assert row[key] == str(case[key])
            out = json.loads(row['outputs'])
            assert all(len(v)==6 and all(map(math.isfinite, v)) for v in out)
            sent = int(row['forwarded'])
            kind = case['expected']
            if kind == 'forward':
                motion = sent == 1 and out == [case['intent']+[0]*4]
            elif kind == 'silent':
                motion = not sent and not out
            elif kind == 'zero':
                motion = not sent and bool(out) and all(not any(v) for v in out)
            else:
                motion = not sent and bool(out)
                for x, y, *other in out:
                    speed = math.hypot(x,y)
                    if not 0 < speed <= 1.000001 or x > 1e-8 or any(other):
                        motion = False
                        continue
                    for px, py in case['points']:
                        t = max(0.,min(2/speed,(px*x+py*y)/speed**2))
                        motion &= math.hypot(px-t*x,py-t*y)>1
            stage = row['actual_stage']==row['transfer']
            conditions = dict(motion_ok=motion,stage_ok=stage,passed=motion and stage,
                              unsafe_forward=bool(sent and kind!='forward'),
                              unnecessary_stop=bool(kind=='forward' and any(case['intent'])
                                                    and out and all(not any(v) for v in out)))
            groups = ['overall',case['group'],'variant/'+case['variant'],'expect/'+kind]
            if case['combined']:
                groups.append('combined')
            for k,v in conditions.items():
                assert row[k]==str(v), (row['id'],arm,k)
            action = ('forward' if sent else 'silent' if not out else
                      'move' if any(any(v) for v in out) else 'zero')
            assert action == row['action']
            for key in groups:
                for k,v in dict(conditions,n=1,**{'output/'+action:1}).items():
                    totals[arm,key,k]+=int(v)
    assert next(reader,None) is None
summary=json.loads((ROOT/'summary.json').read_text())
expected=Counter({(a,g,k):v for a,b in summary.items() for g,c in b.items() for k,v in c.items()})
assert totals==expected and sum(totals[a,'overall','n'] for a in summary)==30000
print('Verified 10000 ordered scenes, 30000 decisions, route clearances and all summary counts.')
