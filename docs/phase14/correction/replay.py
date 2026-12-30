"""Verify corrected flight records with the same generated checker as the 500-case campaign."""
import contextlib
import csv
import hashlib
import io
import json
from pathlib import Path
import runpy
import tempfile
from zipfile import ZipFile

from regression import CASES, HERE, SUP, ROOT, campaign, check_inputs


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def replay():
    plan = check_inputs()
    inputs = {r['name']:r for r in plan}
    report = json.loads((HERE/'results.json').read_text())
    require(digest((ROOT/SUP).read_bytes())==report['controller'], 'controller version')
    parent = json.loads((HERE.parent/'flight/results.json').read_text())
    require(report['checker']==parent['checker'], 'original checker version')
    attempts = report['runs']
    require([r['name'] for r in attempts]==CASES,'ordered runs')
    with tempfile.TemporaryDirectory() as tmp, ZipFile(HERE/'traces.zip') as z:
        folder=Path(tmp)
        checker=campaign.generate(folder/'fixture',plan)/'check.py'
        require(digest(checker.read_bytes())==report['checker'],'generated checker')
        check=runpy.run_path(str(checker))['check']
        with (HERE/'results.csv').open(newline='') as csvfile:
            for i,(r,table) in enumerate(zip(attempts,csv.DictReader(csvfile),strict=True),1):
                name=r['name']
                require(r['index']==i and all(table[k]==str(r[k]) for k in table),'table mismatch')
                case=inputs[name]
                dst=folder/f'{i:02}'/name
                dst.mkdir(parents=True)
                for f in ('driver.log','commands.csv','motion.csv','result.json'):
                    data=z.read(f'{i:02}/{name}/{f}')
                    require(digest(data)==r['hashes'][f],f)
                    (dst/f).write_bytes(data)
                a=json.loads((dst/'result.json').read_text())
                require([a[k] for k in ('scenario','speed_factor','walls','offset','min_gap','contacts')]==
                        [name,case['speed'],case['walls'],case['offset'],r['gap'],r['contacts']],name)
                output=io.StringIO()
                with contextlib.redirect_stdout(output):
                    passed=bool(check(dst,False))
                require(passed==r['passed'] and output.getvalue().strip()==r['detail'],name)
    print('Corrected regression:', sum(r['passed'] for r in attempts), 'passes in', len(attempts),
          'runs including', sum(r['name']=='p456' for r in attempts), 'p456 runs')


if __name__=='__main__':
    replay()
