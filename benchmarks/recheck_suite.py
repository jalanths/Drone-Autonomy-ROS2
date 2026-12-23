"""Check one complete campaign against its frozen fixture and the seeded plan."""
import contextlib
import hashlib
import io
import json
from pathlib import Path
import runpy
import sys
from crossings import plan

run=Path(sys.argv[1]).resolve()
fixture=run/'fixture'
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def require(condition,label):
    if not condition:
        raise ValueError(label)

cases=plan()
require(json.loads((run/'plan.json').read_text())==cases,'Plan changed')
manifest=Path('docs/phase7/candidate.sha256')
for line in manifest.read_text().splitlines():
    checksum,name=line.split('  ',1)
    if name.startswith('src/drone_autonomy/') or name=='scripts/run_mission.sh':
        require(digest(fixture/name)==checksum,name)
checker=fixture/'scripts/retrace/check.py'
# Execute only the canonical fixture assembled from this checkout.
from crossings import fixture as build_fixture
import tempfile
with tempfile.TemporaryDirectory() as tmp:
    build_fixture(Path(tmp),plan())
    for f in ('check.py','crossing.csv','outbound.csv'):
        require(digest(Path(tmp)/'scripts/retrace'/f)==digest(checker.with_name(f)),f)
check=runpy.run_path(str(checker))['check']
rows=[json.loads(line) for line in (run/'verdicts.jsonl').read_text().splitlines()]
require(len(rows)==len(cases)==100,'Require exactly 100 trials')
for case,row in zip(cases,rows):
    key=case['name']
    require(all(row[k]==v for k,v in case.items()),key)
    d=run/key
    result=json.loads((d/'result.json').read_text())
    require((result['scenario'],result['speed_factor'],result['offset'],result['walls'])==
            (key,case['speed'],case['offset'],case['walls']),key)
    buf=io.StringIO()
    with contextlib.redirect_stdout(buf):
        verdict=bool(check(d,False))
    require(verdict==row['passed'] and buf.getvalue().strip()==row['detail'],key)
    row.update({k:result[k] for k in ('contacts','contact_messages','min_gap','status','armed')})
    row['hashes']={f:digest(d/f) for f in ('result.json','motion.csv','commands.csv','driver.log')}
out=dict(manifest=digest(manifest),checker=digest(checker),records=rows)
expected=json.loads(Path('docs/phase7/validation-crossings.json').read_text())
for r in expected['records']:
    r.pop('redacted_driver_sha256')
require(out==expected,'Recorded suite differs from published evidence')
print(sum(r['passed'] for r in rows),'passes',sum(r['contacts'] for r in rows),'contacts',
      min((r['min_gap'],r['name']) for r in rows))
