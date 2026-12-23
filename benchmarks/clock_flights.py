"""Summarize a separate clock candidate without pooling baseline city outcomes."""
import csv
import hashlib
import json
import sys
from collections import Counter
from pathlib import Path
sys.path.insert(0,'scripts')
from check_city import passed

def summarize(folder):
    times=set()
    armed=False
    disarm=None
    pose=None
    with (folder/'events.csv').open() as stream:
        rows=csv.reader(stream)
        next(rows)
        for row in rows:
            t=int(row[0])
            times.add(t)
            if row[2]=='pose':
                pose=float(row[5])
            if row[2]=='fcu':
                if armed and row[4]=='False' and disarm is None:
                    disarm=dict(sim_ns=t,prior_pose_z_m=pose)
                armed=row[4]=='True'
    ts=sorted(times)
    step,count=Counter(b-a for a,b in zip(ts,ts[1:])).most_common(1)[0]
    log=(folder/'autonomy.log').read_text()
    summary=json.loads((folder/'summary.json').read_text())
    encounters,=json.loads((folder/'encounters.json').read_text())
    return dict(duration_s=summary['duration_s'],peak_z_m=summary['peak_z_m'],
                moving_gaps_m=summary['moving_block_origin_gaps_m'],
                static_gap_m=summary['static_origin_gap'][0],
                unmatched=encounters['unmatched'],beyond_8m=encounters['beyond_8m'],
                flight=folder.name,passed=bool(passed(folder)),modal_event_step_ns=step,
                modal_count=count,intervals=len(ts)-1,disarm=disarm,
                rejected=log.count('Scan rejected age_s='),faults=log.count('FAULT '),
                aborts=[line.split('MISSION ABORTED')[-1] for line in log.splitlines() if 'MISSION ABORTED' in line],
                hashes={f:hashlib.sha256((folder/f).read_bytes()).hexdigest()
                        for f in ['events.csv','summary.json','autonomy.log','encounters.json']},
                **{key:summary[key] for key in ('waypoints','contact_frames','landed_disarmed','final_z_m')})

base=Path(sys.argv[1])
results=[summarize(base/f'city{i}') for i in range(1,4)]
Path(sys.argv[2] if len(sys.argv)>2 else 'docs/phase7/clock-flights.json').write_text(json.dumps(results,indent=2)+'\n')
for r in results:
    print({k:v for k,v in r.items() if k!='hashes'})
