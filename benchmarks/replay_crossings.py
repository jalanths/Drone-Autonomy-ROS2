"""Rescore sanitized candidate traces using the reviewed checker. Requires NumPy."""
import contextlib
import hashlib
import io
import json
from pathlib import Path
import runpy
import tempfile
from zipfile import ZipFile

from crossings import fixture, plan

base=Path(__file__).resolve().parents[1]/'docs/phase7'
report=json.loads((base/'validation-crossings.json').read_text())
cases=plan()
if len(report['records'])!=len(cases):
    raise ValueError('Missing trials')
with tempfile.TemporaryDirectory() as tmp, ZipFile(base/'trajectories.zip') as archive:
    folder=Path(tmp)
    fixture(folder,cases)
    checker=folder/'scripts/retrace/check.py'
    if hashlib.sha256(checker.read_bytes()).hexdigest()!=report['checker']:
        raise ValueError('Checker mismatch')
    check=runpy.run_path(str(checker))['check']
    for case,row in zip(cases,report['records']):
        d=folder/case['name']
        d.mkdir()
        if any(row[k]!=v for k,v in case.items()):
            raise ValueError(d.name)
        for name in ('result.json','motion.csv','commands.csv','driver.log'):
            data=archive.read(d.name+'/'+name)
            expected=row['redacted_driver_sha256'] if name=='driver.log' else row['hashes'][name]
            if hashlib.sha256(data).hexdigest()!=expected:
                raise ValueError(d.name+' '+name)
            (d/name).write_bytes(data)
        result=json.loads((d/'result.json').read_text())
        if any(row[k]!=result[k] for k in ('min_gap','contacts','status','armed','contact_messages')):
            raise ValueError(d.name+' summary mismatch')
        buf=io.StringIO()
        with contextlib.redirect_stdout(buf):
            verdict=bool(check(d,False))
        if verdict!=row['passed'] or buf.getvalue().strip()!=row['detail']:
            raise ValueError(d.name+' result mismatch')
print('Verified',len(cases),'recorded crossings including trajectory and contact gates')
