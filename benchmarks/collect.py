"""Publish only aggregate test fields. No machine paths or raw operator logs."""
import argparse
import csv
import json
from pathlib import Path
import re
from statistics import median
import sys
import xml.etree.ElementTree as ET

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts'))
from check_city import passed
logs=root/'.run_logs'
target=root/'docs/phase7'
parser=argparse.ArgumentParser()
parser.add_argument('--operator-session',default='operator-5J4Oup')
parser.add_argument('--transport',default='dds01')
parser.add_argument('--pairs',nargs='+',default=['pairs01','pairs02'])
parser.add_argument('--city',default='city7c')
parser.add_argument('--runs',nargs='*',default=['gust7'])
args=parser.parse_args()

def dump(name,data):
    (target/name).write_text(json.dumps(data,indent=1,allow_nan=False)+'\n')

def suite(name):
    xml=ET.parse(logs/name/'results.xml')
    return [dict(case=c.get('name'),passed=not any(c.find(t) is not None for t in ('failure','error','skipped')),
                 fields={p.get('name'):p.get('value') for p in c.iter('property')})
            for c in xml.iter('testcase')]

pairs=[suite(name) for name in args.pairs]
dump('paired.json',pairs)
dump('comparison.json',suite('triplet02'))
dump('cadence.json',suite('cadence01'))
transport=suite(args.transport)
log=(logs/args.transport/'transport.log').read_text()
measurements=re.findall(r'(\w+) status latency ([\d.]+) s, ([^\n]+)',log)
if len(measurements)!=len(transport):
    raise ValueError('Missing status timings')
for item,(key,latency,status) in zip(transport,measurements):
    if '['+key+'-' not in item['case']:
        raise ValueError(item)
    item.update(status=status,latency_ms=round(float(latency)*1000))
dump('transport.json',transport)
cities=[]
for folder in sorted((logs/'p22').glob(args.city+'_[1-5]/city[1-3]')):
    if not (folder/'end').exists():
        continue
    row=dict(id=folder.parent.name+'_'+folder.name,termination=(folder/'end').read_text().strip())
    try:
        row['passed']=bool(passed(folder))
        summary=json.loads((folder/'summary.json').read_text())
        row.update({k:summary[k] for k in ['waypoints','peak_z_m','moving_block_origin_gaps_m',
            'contact_frames','landed_disarmed','publishers']})
        row['static_origin_gap_m']=summary['static_origin_gap'][0]
    except (ValueError,KeyError,OSError,TypeError,IndexError):
        row.update(passed=False,incomplete=True)
    cities.append(row)
operators=[]
for i in range(1,11):
    session_log=logs/args.operator_session/f'{i}.log'
    folders=[Path(line).name for line in session_log.read_text().splitlines()
             if Path(line).name.startswith('phase2-loss-keyboard-') and line.startswith('/')]
    if len(folders)!=1:
        raise ValueError(session_log)
    folder=logs/folders[0]
    path=folder/'recovery.json'
    record=json.loads(path.read_text()) if path.exists() else dict(passed=False,incomplete=True)
    if record.get('passed'):
        ts=record['seconds']
        states=json.loads((folder/'fcu.json').read_text())
        loiter=next(t for t,mode,connected,armed in states if mode=='LOITER' and connected and armed)
        with (folder/'outputs.csv').open() as stream:
            outputs=[list(map(float,row)) for row in csv.reader(stream)]
        record['last_command_to_loiter_s']=loiter-outputs[-1][0]
        record['observer_loiter_first']=ts['FCU_LOITER']<=ts['MANUAL']
        record['loiter_minus_manual_ms']=1000*(ts['FCU_LOITER']-ts['MANUAL'])
        record['steer_to_land_s']=ts['land']-ts['steer']
        record['five_second_wait']=record['steer_to_land_s']>=5.
        record['remaining_transfer_deadline_s']=5-(ts['MANUAL']-ts['TAKEOVER_REQUESTED'])
    operators.append(record)
reaction=[r['reaction_s'] for r in operators if r.get('reaction_s') is not None]
crossings={'Seeded crossings':json.loads((target/'physics.json').read_text())['records']}
for name in args.runs:
    data=logs/name/'verdicts.jsonl'
    if data.exists():
        crossings[name]=[json.loads(line) for line in data.read_text().splitlines()]
dump('campaign.json',dict(interrupted=[n+'_city1' for n in ('city7_1','city7b_1') if (logs/'p22'/n/'city1'/'start').exists()],city=cities,operator=operators,crossings=crossings,
     reaction_median_s=median(reaction) if reaction else None,
     reaction_max_s=max(reaction,default=None)))
for group in [*pairs,transport,cities,operators,*crossings.values()]:
    print(sum(r['passed'] for r in group),'/',len(group))
