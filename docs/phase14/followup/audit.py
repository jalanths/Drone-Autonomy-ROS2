"""Offline checks for the scripted follow-up and the separate corrected flight batch."""
import csv
import hashlib
import io
import json
import sys
from zipfile import ZipFile

from selection import HERE, regression, select
sys.path.insert(0, str(HERE.parent/"correction"))
import replay as corrected


def require(ok, what):
    if not ok:
        raise ValueError(what)


def auto():
    data = json.loads((HERE/'scripted.json').read_text())
    require(data['controller']==hashlib.sha256((regression.ROOT/regression.SUP).read_bytes()).hexdigest(),
            'controller digest')
    names = ['silent1','silent2','silent3','ack_only','recovery']
    require([r['id'] for r in data['attempts']]==names, 'attempt order')
    require([r['status'] for r in data['attempts']]==['pass','incomplete','pass','pass','pass'],
            'published handover totals')
    with ZipFile(HERE/'scripted.zip') as archive:
        for row in data['attempts']:
            key = row['id']
            case = 'silent' if key.startswith('silent') else key
            raw = {}
            for file, expected in row['files'].items():
                payload = archive.read(key+'/'+file)
                require(hashlib.sha256(payload).hexdigest()==expected,key+'/'+file)
                raw[file] = payload.decode()
            if row['status']=='incomplete':
                require(row['exit']!=0 and 'BadDrawable' in raw['diagnostic.txt'] and
                        'No qualifying cruise window' in raw['diagnostic.txt'],
                        'Missing startup failure record')
                print(key,'INCOMPLETE before injection')
                continue
            r = json.loads(raw['recovery.json' if case=='recovery' else 'handover.json'])
            t = r['seconds']
            require(r['case']==case and row['status']==('pass' if row['exit']==0 else 'fail'), key)
            require('FAULT stale scan' in raw['statuses.csv'], key+' stale scan')
            output = [list(map(float,x)) for x in csv.reader(io.StringIO(raw['outputs.csv']))]
            poses = [list(map(float,x)) for x in csv.reader(io.StringIO(raw['motion.csv']))]
            states = json.loads(raw['fcu.json'])
            moving = [i for i,v in enumerate(output) if any(v[2:])]
            require(moving and moving[-1]+1<len(output),key+' transition')
            first = output[moving[-1]+1][0]
            if case=='recovery':
                loiter = next(s[0] for s in states if s[1:]==['LOITER',True,True])
                origin = loiter-t['FCU_LOITER']
                sequence = [t[k] for k in ('TAKEOVER_REQUESTED','display','ack_sent',
                            'TAKEOVER_ACKNOWLEDGED','mode_sent','MANUAL','steer','land',
                            'disarm','resume','RECOVERY_RESTART_REQUIRED')]
                elapsed = t['MANUAL']-t['TAKEOVER_REQUESTED']
                require(r['passed'] and sequence==sorted(sequence) and 0<=elapsed<5 and
                        t['mode_sent']<t['FCU_LOITER']<t['steer'] and r['response_mps']>.15 and
                        0<=first-origin<.6 and output[-1][0]<=origin+t['MANUAL']+.1 and
                        states[-1][1:]==['LAND',True,False] and abs(poses[-1][4])<.25 and
                        poses[-1][-1]<.1 and poses[-1][0]-origin-t['RECOVERY_RESTART_REQUIRED']>1.5,
                        key+' recovery')
            else:
                elapsed = t['FAILSAFE']-t['TAKEOVER_REQUESTED']
                # No independent injection clock in the legacy harness. Anchor the
                # command trace to the saved zero latency for consistency checks.
                end = first-r['zero_delay_s']+t['FAILSAFE']
                require(4.8<elapsed<5.3 and 0<=t['TAKEOVER_REQUESTED']<.6 and
                        0<=r['zero_delay_s']<.6 and 'MANUAL' not in t and
                        ('ack_sent' in t)==(case=='ack_only') and
                        ('TAKEOVER_ACKNOWLEDGED' in t)==(case=='ack_only') and
                        sum(x[0]>end+.1 for x in output)==r['late_commands']>=20 and
                        poses[-1][0]-end>1 and poses[-1][-1]<.1 and 3.5<poses[-1][4]<=4 and
                        3.5<r['min_z']<=r['max_z']<=4 and states[-1][1:]==['GUIDED',True,True],
                        key+' timeout')
            print(key,row['status'],round(elapsed,3),'s')


def crossings():
    cases=select()
    require(cases==(HERE/'order.txt').read_text().split(),'plan changed')
    records=json.loads((HERE/'results.json').read_text())['runs']
    require(len(records)==len(cases)==18, 'crossing count')
    require(all(r['exit_code']==0 and r['passed'] is True and r['contacts']==0 for r in records),
            'published crossing totals')
    # Use the exact archived checker and the same trace and CSV checks as December.
    corrected.CASES=cases
    corrected.HERE=HERE
    corrected.replay()


if __name__=='__main__':
    auto()
    if sys.argv[1:]!=['--scripted-only']:
        crossings()
