"""Export sanitized callback records and build the self-contained review page."""
import argparse
import csv
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from crossings import plan

root = Path(__file__).resolve().parents[1]
target = root/'docs/phase7'
evidence = root/'docs/phase6/evidence'
args = argparse.ArgumentParser()
args.add_argument('--import-xml',type=Path)
args.add_argument('--check',action='store_true')
opt = args.parse_args()
if opt.import_xml:
    entries = []
    for case in ET.parse(opt.import_xml).iter('testcase'):
        entries.append(dict(name=case.get('name'),passed=not any(case.find(k) is not None
            for k in ['skipped','error','failure']),properties=[
            [p.get('name'),p.get('value')] for p in case.iter('property')]))
    (target/'callbacks.json').write_text(json.dumps(entries,indent=1)+'\n')
entries=json.loads((target/'callbacks.json').read_text())
expected={f'test_{k}[{prefix}{i}]' for k,prefix,count in [
    ('dropout','',30),('beam','True-',20),('beam','False-',30),('transfer','',20)] for i in range(count)}
if len(entries)!=100 or set(e['name'] for e in entries)!=expected:
    raise ValueError('Incomplete or duplicate callback cases')
data={}
for name in ('old1','old2','original1','original2'):
    with (evidence/name/'motion.csv').open() as f:
        rows=[list(map(float,row)) for row in csv.reader(f)]
    data[name]=[[round(x,4) for x in row[:6]]+[round(math.hypot(*(
        max(abs(row[j]-row[j+3])-1.5,0) for j in (1,2,3))),4)] for row in rows]
with (evidence/'cities.csv').open() as f:
    cities=list(csv.DictReader(f))
with (evidence/'original1/commands.csv').open() as f:
    veto=next(float(r['seconds']) for r in csv.DictReader(f) if 'separation' in r['latest_status'])
payload=dict(handover=json.loads((target/'handover/results.json').read_text())['attempts'],
             followup=json.loads((target/'followup.json').read_text()),campaign=json.loads((target/'campaign.json').read_text()),
             faults=json.loads((target/'transport.json').read_text()),traces=data,cities=cities,veto=veto,passed=sum(e['passed'] is True for e in entries),
             events=json.loads((evidence/'keyboard.json').read_text())['seconds'])
page=(root/'benchmarks/review.html.in').read_text().replace('__DATA__',json.dumps(payload,separators=(',',':')).replace('<','\\u003c'))
for filename,content in [('index.html',page),('plan.json',json.dumps(plan(),indent=2)+'\n')]:
    path=target/filename
    if opt.check:
        if path.read_text()!=content:
            raise ValueError('Regenerate '+filename)
    else:
        path.write_text(content)
print(f"Callback records {payload['passed']}/100 passed. See physics.json for scored seeded runs.")
if payload['passed']!=100:
    raise SystemExit(1)
