"""Recompute frozen flight verdicts without starting ROS. Requires Python 3.10 and NumPy."""
import contextlib,hashlib,io,json,runpy,tempfile,zipfile,statistics
from pathlib import Path
from campaign import base,generate,verify
def require(condition,reason):
    if not condition:raise ValueError(reason)
def digest(b):return hashlib.sha256(b).hexdigest()
plan=verify()
report=json.loads((base/'results.json').read_text())
rows=iter(report['attempts'])
final=[]
with tempfile.TemporaryDirectory() as tmp, zipfile.ZipFile(base/'traces.zip') as archive:
    folder=Path(tmp)
    checker=generate(folder,plan)/'check.py'
    require(digest(checker.read_bytes())==report['checker'],'checker')
    check=runpy.run_path(str(checker))['check']
    for item in plan:
        name=item['name']
        for attempt in (1,2):
            r=next(rows)
            require(r['attempt']==attempt and all(r[k]==v for k,v in item.items()),name)
            if r['passed'] is None:
                require(r['detail']=='incomplete',name)
                continue
            d=folder/name
            d.mkdir()
            for f in ('motion.csv','commands.csv','driver.log','result.json'):
                data=archive.read(name+'/'+f)
                require(digest(data)==r['hashes'][f],name+'/'+f)
                (d/f).write_bytes(data)
            a=json.loads((d/'result.json').read_text())
            require([a[k] for k in ('scenario','offset','walls','speed_factor','min_gap','contacts')]==
                    [name,item['offset'],item['walls'],item['speed'],r['gap'],r['contacts']],name)
            output=io.StringIO()
            with contextlib.redirect_stdout(output):
                verdict=bool(check(d,False))
            require(verdict==r['passed'] and output.getvalue().strip()==r['detail'],name)
            break
        final.append(r)
    require(next(rows,None) is None,'unexpected attempt')
for g in ('all','footpath','courtyard','delivery'):
    subset=[r for r in final if g=='all' or r['kind']==g]
    scored=[r for r in subset if r['passed'] is not None]
    print(g,'planned',len(subset),'scored',len(scored),'passes',sum(r['passed'] for r in scored),
          'first passes',sum(r['attempt']==1 and r['passed'] for r in scored),
          'contact records',sum(r['contacts'] for r in scored))
    if scored:print('closest',min((r['gap'],r['name']) for r in scored),'median',statistics.median(r['gap'] for r in scored))
print('attempts',len(report['attempts']))
