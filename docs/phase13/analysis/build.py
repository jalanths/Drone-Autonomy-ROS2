"""Render only exported evidence. No ROS, reruns or network."""
import csv
import io
import json
import math
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
parent = here.parent
def load(name):
    return json.loads((parent/name).read_text())


def interval(f, n):
    if not n:
        return None
    z = 1.959963984540054
    p = f/n
    midpoint = (p+z*z/(2*n))/(1+z*z/n)
    half = z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/(1+z*z/n)
    return [round(100*max(0,midpoint-half),3),round(100*min(1,midpoint+half),3)]


def save(name, data):
    path=here/name
    if '--check' in sys.argv:
        if path.read_bytes()!=data.encode():
            raise ValueError(f'Stale analysis {name}')
    else:
        path.write_text(data)


def main():
    flights = load('flight/results.json')['records']
    plan = {r['name']:r for r in load('flight/plan.json')}
    by_id = {r['name']:r for r in flights}
    if len(plan)!=50 or len(by_id)!=len(flights) or not by_id.keys()<=plan.keys():
        raise ValueError('Unexpected plan or extra results')
    failures=io.StringIO()
    out=csv.writer(failures,lineterminator='\n')
    out.writerow(['experiment','arm','case_or_variant','checks','failures','motion_misses','stage_misses','detail'])
    for name,case in plan.items():
        r=by_id.get(name)
        if not r:
            out.writerow(['physics','full',name,0,'','','','unscored'])
        elif any(r[k]!=v for k,v in case.items()) or type(r['passed'])!=bool:
            raise ValueError(name)
        elif not r['passed']:
            out.writerow(['physics','full',name,1,1,'','',r['detail']])
    stats={}
    for kind in ['all','original','mirror','blocked','opposite','corridor']:
        rows=[r for r in flights if kind=='all' or r['kind']==kind]
        n=len(rows)
        f=sum(not r['passed'] for r in rows)
        stats[kind]=dict(n=n,failed=f,interval=interval(f,n),
                         min_gap=min((r['min_gap'] for r in rows),default=None),
                         contacts=sum(r['contacts'] for r in rows))
    if sum(v['n'] for k,v in stats.items() if k!='all')!=len(flights):
        raise ValueError('Unknown geometry')
    counts=load('randomized/summary.json')
    for arm in ('full','hold','legacy'):
        for k,r in counts[arm].items():
            if k.startswith('variant/') and r['passed']!=r['n']:
                out.writerow(['callback',arm,k[8:],r['n'],r['n']-r['passed'],
                              r['n']-r['motion_ok'],r['n']-r['stage_ok'],'motion and stage can overlap'])
    probes=load('analysis/probes.json')
    for r in probes:
        if not r['passed']:
            out.writerow(['probe','full',r['id'],1,1,'','',r['description']])
    data=dict(stats=stats,flights=[{k:r[k] for k in ('name','kind','passed','min_gap','contacts','detail')}
                                    for r in flights],
              checks={arm:{k:{field:r[field] for field in ('n','passed','motion_ok','unsafe_forward')}
                        for k,r in items.items() if not '/' in k} for arm,items in counts.items()},
              probes=[{k:r[k] for k in ('description','passed','stages')} for r in probes])
    save('failures.csv',failures.getvalue())
    save('review.js','const evidence = '+json.dumps(data,sort_keys=True,allow_nan=False)+';\n')
    save('intervals.json',json.dumps(stats,indent=2,allow_nan=False)+'\n')
    print('Scored flight summaries',stats['all'])


if __name__ == '__main__':
    main()
