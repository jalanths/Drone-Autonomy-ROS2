"""Offline only. From the project root use python3 docs/phase13/flight/replay.py."""
from pathlib import Path
import contextlib,hashlib,io,json,runpy,sys,tempfile,zipfile
base=Path(__file__).resolve().parent
root=base.parents[2]
def require(condition,reason):
    if not condition:raise ValueError(reason)
def digest(b):return hashlib.sha256(b).hexdigest()
for line in (base/'freeze.sha256').read_text().splitlines():
    sha,path=line.split('  ',1)
    require(digest((root/path).read_bytes())==sha,path)
sys.path.insert(0,str(root/'benchmarks'))
import crossings
crossings.SEED=2905132026
plan=crossings.plan()
require(plan[:50]==json.loads((base/'plan.json').read_text()),'plan')
report=json.loads((base/'results.json').read_text())
rows=report['records']
require(len(rows)==50,'count')
with tempfile.TemporaryDirectory() as tmp,zipfile.ZipFile(base/'traces.zip') as z:
    dst=Path(tmp)
    crossings.fixture(dst,plan)
    path=dst/'scripts/retrace/check.py'
    require(digest(path.read_bytes())==report['checker'],'checker')
    check=runpy.run_path(str(path))['check']
    for c,r in zip(plan,rows):
        k=c['name']
        require(all(r[key]==val for key,val in c.items()),k)
        d=dst/k
        d.mkdir()
        for name in ['motion.csv','commands.csv','result.json','driver.log']:
            b=z.read(k+'/'+name)
            require(digest(b)==r['hashes'][name],k+'/'+name)
            (d/name).write_bytes(b)
        a=json.loads((d/'result.json').read_text())
        require([a[key] for key in ['scenario','offset','walls','speed_factor']]==[k,c['offset'],c['walls'],c['speed']],k)
        require(all(a[key]==r[key] for key in ['contacts','contact_messages','min_gap','status','armed']),k)
        buf=io.StringIO()
        with contextlib.redirect_stdout(buf):v=bool(check(d,False))
        require(v==r['passed'] and buf.getvalue().strip()==r['detail'],k)
print('Reproduced',len(rows),'verdicts.',sum(r['passed'] for r in rows),'passes.',sum(r['contacts'] for r in rows),'contact records.')
print('Smallest model-origin gap',min((r['min_gap'],r['name']) for r in rows))
