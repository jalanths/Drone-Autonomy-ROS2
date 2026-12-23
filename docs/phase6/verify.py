"""Offline check of selected simulation evidence. No ROS, network or vehicle."""
from pathlib import Path
from statistics import median
import csv
import hashlib
import json
import math
import sys

BASE = Path(__file__).resolve().parent
E = BASE / 'evidence'


def require(condition, explanation):
    if not condition:
        raise ValueError(explanation)


def read(name):
    return json.loads((E/name).read_text())


def main():
    for line in (BASE/'SHA256SUMS').read_text().splitlines():
        digest, item = line.split('  ', 1)
        require(hashlib.sha256((BASE/item).read_bytes()).hexdigest() == digest, item)
    for key in ('old1','old2','original1','original2'):
        result = read(key+'/result.json')
        with (E/key/'motion.csv').open() as stream:
            points = [list(map(float,row)) for row in csv.reader(stream)]
        require(points[0][0] <= .2 and points[-1][0] >= 15.7, key)
        require(all(len(row)==7 and all(map(math.isfinite,row)) for row in points), key)
        gaps = [math.hypot(*(max(abs(row[j]-row[j+3])-1.5,0) for j in (1,2,3))) for row in points]
        z = [row[3] for row in points]
        require(math.isclose(min(gaps),result['min_gap'],abs_tol=1e-6),key)
        require(result['contact_messages'] > 0, key)
        if key.startswith('old'):
            require(result['contacts'] > 0 and min(z)<2, 'Baseline failed to reproduce contact')
        else:
            require(result['contacts']==0 and min(gaps)>=1.2 and min(z)>=3.5 and max(z)<=4,key)
            require('VETO separation' in (E/key/'supervisor.txt').read_text(),key)
        print(f"{key:10} minimum origin gap {min(gaps):.3f} m, contact records {result['contacts']}")
    with (E/'original1/commands.csv').open() as f:
        event = next(r for r in csv.DictReader(f) if r['latest_status']=='VETO separation')
    require(float(event['seconds']) < 5.4 and float(event['enu_y']) < -.9,'Missing substitution during hover')
    print(f"At {float(event['seconds']):.2f} s the scripted hover became a sidestep of {float(event['enu_y']):.3f} m/s on ENU Y.")
    cities = read('cities.json')['attempts']
    for batch in ('Clean A','Clean B'):
        rows = [r for r in cities if r['series']==batch]
        require(sorted(r['trial'] for r in rows)==[1,2,3],batch)
        for r in rows:
            require(r['passed'] and r['contacts']==r['distant']==r['unmatched']==0 and r['peak_z_m']<=4
                    and min(r['static_gap_m'],r['moving_gap_m'])>=1 and r['duration_s']>0,batch)
        print(batch,'3/3 city missions. Median duration',median(r['duration_s'] for r in rows),'s')
    require(any(r['series']=='Phase 3' and not r['passed'] for r in cities),'Historical failure missing')
    bench = read('benchmark.json')
    require(bench['summary']['runner_exit']==0 and not bench['summary']['missing'],'Campaign incomplete')
    for group,size in [('crossing',11),('fault',9),('regression',3)]:
        rows = [r for r in bench['rows'] if r['group']==group]
        require(len(rows)==size and all(r['verdict']=='PASS' for r in rows),group)
        if group=='crossing':
            require(all(r['gap_m']>=1.2 and r['contacts']==0 for r in rows),group)
            print('11 crossings. Smallest gap %.3f m'%min(r['gap_m'] for r in rows))
    for key in ('scan','mission_avoidance_node','mission_avoidance_node_2','mission_avoidance_node_3'):
        s=read(key+'.json')
        require(0 <= s['zero_delay_ms'] < 600 and s['tail_peak_mps'] < .10 and
                s['peak_displacement_m']<=1.2 and not s['nonzero_after_stop'],key)
    s=read('scan.json')
    print('Scan loss: %.1f ms to zero command, %.3f m peak displacement'%(s['zero_delay_ms'],s['peak_displacement_m']))
    for key in ('silent','ack_only'):
        trial=read(key+'.json')
        times=trial['seconds']
        require('MANUAL' not in times and 4.8<times['FAILSAFE']-times['TAKEOVER_REQUESTED']<5.3,key)
    h=read('keyboard.json')
    t=h['seconds']
    require(h['passed'] and h['late_commands']==0 and h['response_mps']>.15 and
            math.isclose(h['reaction_s'],t['ack_sent']-t['display']) and
            t['display']<t['ack_sent']<t['FCU_LOITER']<t['MANUAL']<t['TAKEOVER_REQUESTED']+5 and
            t['MANUAL']<t['steer']<t['land']<t['disarm']<t['resume']<t['RECOVERY_RESTART_REQUIRED'],'Transfer')
    print("One live operator trial: %.3f s reaction, %.3f s to MANUAL from injection"%(h['reaction_s'],t['MANUAL']))
    print('PASS: recorded evidence checks only. No simulation launched.')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, StopIteration) as exc:
        sys.exit(f'FAIL: {exc}')
