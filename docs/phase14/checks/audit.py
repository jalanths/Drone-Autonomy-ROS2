"""Offline consistency check using a second segment/circle calculation. No ROS."""
import csv,gzip,hashlib,json,math
from collections import Counter
from design import ROOT,stream

if not __debug__:
    raise SystemExit('Use Python without -O')
for name in ('freeze','evidence'):
    for line in (ROOT/(name+'.sha256')).read_text().splitlines():
        digest,path=line.split('  ',1)
        assert hashlib.sha256((ROOT.parents[2]/path).read_bytes()).hexdigest()==digest,path
totals={}
h=hashlib.sha256()
with gzip.open(ROOT/'records.csv.gz','rt',newline='') as f:
    for record,line in zip(csv.DictReader(f),stream(),strict=True):
        h.update(line)
        r=json.loads(line)
        assert all(str(r[k])==record[k] for k in ('id','seed','group'))
        expected=r['expected']
        assert expected==json.loads(record['expected'])
        observations=json.loads(record['observations'])
        assert not record['error'] and len(observations)==1+(expected[1] is not None)
        for index,(sent,out,stage,status) in enumerate(observations):
            mode=expected[index]
            assert all(len(v)==6 and all(map(math.isfinite,v)) for v in out)
            assert sent==int(mode=='forward')
            if mode=='forward':
                assert out==[r['cmd']+[0]*4]
            elif mode=='zero':
                assert out and all(not any(v) for v in out)
            elif mode=='silent':
                assert not out
            else:
                assert mode=='escape' and out
                for x,y,*rest in out:
                    v=math.hypot(x,y)
                    assert 0<v<=1.000001 and not any(rest)
                    assert math.cos(r['a'])*x+math.sin(r['a'])*y<=1e-7
                    for a,b in r['points']:
                        along=(a*x+b*y)/v
                        disc=1-((a*y-b*x)/v)**2
                        if disc>=0:
                            assert along+math.sqrt(disc)<0 or along-math.sqrt(disc)>2
        if len(observations)==2:
            assert observations[0][2]==('' if r['group']=='loss_return' else 'TAKEOVER_REQUESTED')
        assert observations[-1][2]==expected[2]
        assert json.loads(record['actual'])==expected and record['passed']=='True'
        for k in (r['group'],'total'):
            totals.setdefault(k,Counter()).update(n=1,passed=1,errors=0,restricted_forwarded=0,false_interventions=0)
assert totals==json.loads((ROOT/'summary.json').read_text()) and totals['total']['n']==50000
assert h.hexdigest()==(ROOT/'plan.sha256').read_text().split()[0]
print('50,000 input labels, full output vectors, stage checks and summary match.')
