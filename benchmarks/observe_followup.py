"""Export only the separately prompted sessions. Preserve incomplete attempts."""
import csv
import json
from pathlib import Path
import sys
from statistics import median

rows=[]
seen=set()
for batch,session in enumerate(sys.argv[1:],1):
    for log in sorted(Path(session).glob('[0-9]*.log'),key=lambda p:int(p.stem)):
        lines=log.read_text().splitlines()
        runs=[Path(line) for line in lines if line.startswith('/') and Path(line).name.startswith('phase2-loss-keyboard-')]
        row=dict(batch=batch,trial=int(log.stem),complete=False)
        rows.append(row)
        if not runs:
            continue
        run,=runs
        if run in seen:
            raise ValueError('Duplicate operator record')
        seen.add(run)
        if not (run/'recovery.json').exists():
            continue
        data=json.loads((run/'recovery.json').read_text())
        t=data['seconds']
        if not data['passed']:
            row.update(data,complete=True)
            if 'MANUAL' not in t:
                row['raw_harness_count_without_manual']=row.pop('late_commands')
                row['late_commands']=None
            continue
        states=json.loads((run/'fcu.json').read_text())
        loiter=next(ts for ts,mode,connected,armed in states if mode=='LOITER' and connected and armed)
        with (run/'outputs.csv').open() as stream:
            commands=[list(map(float,x)) for x in csv.reader(stream)]
            last=max(x[0] for x in commands)
            row['after_loiter']=sum(x[0]>=loiter for x in commands)
            row['nonzero_after_loiter']=sum(x[0]>=loiter and any(x[2:]) for x in commands)
        wait=t['land']-t['steer']
        row.update(data,complete=True,wait_s=wait,full_window=wait>=5,
                   countdown_finished=any('Observation complete.' in x for x in lines),
                   last_output_before_loiter_s=loiter-last,
                   observer_loiter_first=t['FCU_LOITER']<=t['MANUAL'])
good=[r for r in rows if r.get('passed')]
print(len(rows),len(good),sum(r['full_window'] for r in good))
if good:
    for key in ['reaction_s','wait_s','last_output_before_loiter_s']:
        vals=[r[key] for r in good]
        print(key,min(vals),median(vals),max(vals))
    print('Ordering flags',sum(not r['observer_loiter_first'] for r in good))
    print('Late commands',sum(r['late_commands'] for r in good))
    print('Manual median',median(r['seconds']['MANUAL'] for r in good))
if rows and all(r['complete'] for r in rows):
    Path('docs/phase7/followup.json').write_text(json.dumps(rows,indent=2)+'\n')
