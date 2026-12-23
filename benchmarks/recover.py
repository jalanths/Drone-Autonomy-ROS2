"""Re-score complete records with their frozen checker, never edit original files."""
from pathlib import Path
import json,sys,subprocess
from crossings import plan
base=Path('.run_logs')
out=base/'recovered7'
out.mkdir(exist_ok=True)
records={}
for name in sys.argv[1:]:
    folder=base/name
    if json.loads((folder/'plan.json').read_text())!=plan():
        raise ValueError(name)
    for case in plan():
        key=case['name']
        d=folder/key
        if not (d/'result.json').is_file():
            continue
        if key in records:
            raise ValueError('Duplicate '+key)
        check=subprocess.run([sys.executable,str(folder/'fixture/scripts/retrace/check.py'),str(d)],capture_output=True,text=True)
        if check.returncode and ' FAIL ' not in check.stdout:
            raise RuntimeError(check.stderr)
        records[key]=dict(**case,source=name,passed=not check.returncode,detail=check.stdout.strip())
(out/'verdicts.jsonl').write_text(''.join(json.dumps(v)+'\n' for v in records.values()))
print(len(records),'recovered')
