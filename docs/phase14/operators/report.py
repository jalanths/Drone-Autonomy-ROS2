"""Read local captures. No personal identifiers or raw terminal input in output."""
import csv
import json
import statistics
from trial import BASE, ROOT, hashlib, observer, guided_observer


def assess(slot, capture):
    r=json.loads((capture/'recovery.json').read_text())
    if r['case']!='keyboard':
        raise ValueError('Not a keyboard attempt')
    t=r['seconds']
    fired=float((capture/'injection.txt').read_text())
    with (capture/'outputs.csv').open() as stream:
        commands=[(float(row[0])-fired,any(map(float,row[2:]))) for row in csv.reader(stream)]
    after=[(ts,moved) for ts,moved in commands if ts>=0]
    first=next((ts for ts,m in after if not m),None)
    held=first is not None and first<.6 and all(not m for ts,m in after if ts>=first)
    start=t['TAKEOVER_REQUESTED']
    if slot['mode']=='silence':
        end=t.get('FAILSAFE')
        safe=bool(held and 'display' in t and 'ack_sent' not in t and 'MANUAL' not in t
                  and end is not None and 4.8<=end-start<=5.5 and after[-1][0]>=end)
        responded=any(k in t for k in ('ack_sent','TAKEOVER_ACKNOWLEDGED','MANUAL'))
        return dict(mode='silence',silence_gate=safe and not responded,full=False,
                    response_observed=responded, observed_stage='FAILSAFE' if end is not None else 'missing',
                    timeout_s=end-start if end is not None and not responded else None)
    delay=t['MANUAL']-start if 'MANUAL' in t else None
    reacted=r['reaction_s']
    transfer=delay is not None and 0<=delay<5 and 'ack_sent' in t and 'FCU_LOITER' in t
    steering=t['land']-t['steer'] if 'land' in t and 'steer' in t else 0
    return dict(mode=slot['mode'],reaction_s=reacted,transfer_s=delay,transfer=transfer,
                steering_s=steering,response_mps=r['response_mps'],
                full=bool(transfer and held and r['passed'] and steering>=5 and r['response_mps']>.15))


def report():
    result={}
    for folder in sorted(BASE.glob('V0[1-5]')):
        data=(folder/'plan.json').read_bytes()
        if hashlib.sha256(data).hexdigest()!=(folder/'plan.sha256').read_text():
            raise ValueError('Schedule mismatch')
        if (folder/'controller.sha256').read_text()!=hashlib.sha256(
                (ROOT/'src/drone_autonomy/drone_autonomy/safety_supervisor.py').read_bytes()).hexdigest():
            raise ValueError('Participant controller mismatch')
        attempts=[]
        for j,slot in enumerate(json.loads(data),1):
            p=folder/f'{j:02}'
            if not p.exists():
                continue
            try:
                link=(p/'capture.txt').read_text().strip()
                if '/' in link or not link.startswith('phase2-loss-keyboard-'):
                    raise ValueError('Bad link')
                versions = {'original':observer(slot['delay_ms']), 'guided':guided_observer(slot)}
                identity = (p/'observer.sha256').read_text()
                match = [name for name, pair in versions.items()
                         if hashlib.sha256(''.join(pair).encode()).hexdigest()==identity]
                if len(match)!=1:
                    raise ValueError('Observer mismatch')
                row=assess(slot,ROOT/'.run_logs'/link)
                row['observer']=match[0]
            except (OSError,ValueError,TypeError,KeyError,IndexError):
                row=dict(mode=slot['mode'],incomplete=True,full=False)
            attempts.append(dict(slot=j,**row))
        stats={}
        for mode in ['immediate','delayed']:
            subset=[r for r in attempts if r['mode']==mode]
            times=sorted(r['reaction_s'] for r in subset if r.get('reaction_s') is not None)
            stats[mode]=dict(attempted=len(subset),complete=sum(r['full'] for r in subset),
                             transfers=sum(bool(r.get('transfer')) for r in subset),
                             reaction_s=times,median_s=statistics.median(times) if times else None)
        access=(folder/'access.txt').read_text()
        if access not in ('local','rustdesk'):
            raise ValueError('Missing access classification')
        result[folder.name]=dict(access=access,slots=attempts,summary=stats)
    print(json.dumps(dict(participants=len(result),results=result),indent=2,allow_nan=False))


if __name__=='__main__':
    report()
