"""Re-score the December 22 simulation runs without altering raw evidence."""
import contextlib
import hashlib
import io
import json
from pathlib import Path
import runpy
from crossings import plan

root = Path(__file__).resolve().parents[1]
logs = root / '.run_logs'
rows = {}
incomplete = []
expected = {r['name']: r for r in plan()}
for name in ('random7','random7b','random7c','random7d','random7e'):
    run = logs / name
    if json.loads((run/'plan.json').read_text()) != plan():
        raise ValueError(name)
    script = run/'fixture/scripts/retrace/check.py'
    check = runpy.run_path(str(script))['check']
    for folder in sorted(run.glob('case[0-9][0-9][0-9]')):
        key = folder.name
        if not (folder/'result.json').exists():
            incomplete.append([name,key])
            continue
        if key in rows:
            raise ValueError('Duplicate '+key)
        result = json.loads((folder/'result.json').read_text())
        case = expected[key]
        if (result['scenario'],result['speed_factor'],result['offset'],result['walls']) != (
                key,case['speed'],case['offset'],case['walls']):
            raise ValueError(key)
        stream = io.StringIO()
        with contextlib.redirect_stdout(stream):
            passed = bool(check(folder, False))
        rows[key] = dict(**case,source=name,passed=passed,detail=stream.getvalue().strip(),
            contacts=result['contacts'],contact_messages=result['contact_messages'],
            min_gap=result['min_gap'],sha256={f.name:hashlib.sha256(f.read_bytes()).hexdigest()
                for f in [script,folder/'motion.csv',folder/'driver.log',folder/'result.json',folder/'commands.csv']})
if rows.keys()!=expected.keys():
    raise ValueError('Incomplete campaign')
out = dict(incomplete=incomplete,records=[rows[k] for k in expected])
(root/'docs/phase7/physics.json').write_text(json.dumps(out,indent=1)+'\n')
print(incomplete, [k for k,v in rows.items() if not v['passed']])
