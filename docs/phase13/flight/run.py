"""Execute the first 50 balanced inputs with the existing Phase 7 harness."""
import hashlib, json, sys, os
from pathlib import Path
base=Path(__file__).resolve().parent
root=base.parents[2]
os.chdir(root)
src=root/'benchmarks/crossings.py'
sys.path.insert(0,str(src.parent))
original=src.read_text()
if original.count('SEED = 71221')!=1: raise ValueError('unexpected source')
harness=compile(original.replace('SEED = 71221','SEED = 2905132026'),str(src),'exec')
ns={'__name__':'freeze','__file__':str(src)}
exec(harness,ns)
plan=ns['plan']()
if sys.argv[1:]==['--plan']:
    print(json.dumps(plan[:50],indent=2))
    sys.exit()
if json.loads((base/'plan.json').read_text())!=plan[:50]:raise ValueError('plan mismatch')
for row in (base/'freeze.sha256').read_text().splitlines():
    digest,name=row.split('  ')
    if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=digest:raise ValueError(name)
name=sys.argv[1]
first=int(sys.argv[2]) if len(sys.argv)>2 else 0
if not 0<=first<50:raise ValueError('start')
sys.argv=[str(src),name,'--only',*map(str,range(first,50))]
exec(harness,{'__name__':'__main__','__file__':str(src)})
