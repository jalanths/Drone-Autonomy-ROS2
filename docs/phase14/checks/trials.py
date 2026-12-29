"""One fresh mocked supervisor per case. No ROS initialization or physical output."""
import csv
import hashlib
import json
import math
import sys
from collections import Counter
from pathlib import Path
from unittest.mock import patch
from design import ROOT, stream

project=ROOT.parents[2]
sys.path.insert(0,str(ROOT.parents[1]/'phase13/randomized'))
from exercise import Full, Node, Sink, assert_offline, current, np, State, Bool, RCIn, proposal, stamp

GUIDED=lambda: State(connected=True,armed=True,mode='GUIDED')
DEADLINES={'scan':.19,'pose':.5,'fusion':.35,'costmap':2.}


def decide(r):
    with patch.object(Node,'__init__',Sink.discard):
        n=Full()
    now=30.
    n.wall=lambda:now
    n.ros_ns=lambda:round(now*1e9)
    n.on_state(GUIDED())
    n.safety_state=current.SafetyState.NORMAL
    n.started=n.airborne=True
    n.phase='RETRACE' if r['id']%3==0 else 'MISSION'
    n.z,n.yaw=2.7,r['yaw']
    n.sensor_health['fusion']['ok']=True
    n.receipts=dict.fromkeys(n.deadlines,now)
    n.clock_ns=n.ros_ns()
    c,s=math.cos(n.yaw),math.sin(n.yaw)
    p=np.array(r['points'])
    n.points=p@np.array([[c,-s],[s,c]])
    if r['track']:
        pos,vel,radius=r['track']
        n.tracks=[current.TrackedObstacle(np.array(pos),np.array(vel),now,12,True,radius,
                                        evidence=12,surface=p[:21] if len(p)>20 else None)]
    g,eps,k=r['group'],r['eps'],r['stream']
    if g=='fresh_jitter':
        n.receipts[k]-=DEADLINES[k]-eps
        n.receipts['heartbeat']-=.35-eps
    if g in ('dual_stale','loss_return','ack_boundary'):
        n.receipts[k]-=DEADLINES[k]+eps
    if g=='dual_stale':
        n.receipts['heartbeat']-=.35+eps
    if g=='loss_return':
        n.on_state(State(connected=False,armed=True,mode='GUIDED'))
    if g=='clock_latch':
        n.clock_ns+=round(eps*1e9)
        n.receipts['heartbeat']-=.35+eps
    def step():
        n.on_command(proposal(r['cmd'],now,'',0))
        n.tick()
        data=[n.forwarded,n.out.outputs[:],n.transfer,n.status]
        n.out.outputs.clear()
        return data
    steps=[step()]
    if g in ('loss_return','ack_boundary','clock_latch'):
        now+= (5-eps if r['id']%2==0 else 5+eps) if g=='ack_boundary' else abs(r['delta'])+.4
        n.receipts=dict.fromkeys(n.deadlines,now)
        if g=='ack_boundary':
            n.on_acknowledge(Bool(data=True))
            rc=RCIn()
            stamp(rc.header,now)
            rc.channels=[1500]*4
            n.on_rc(rc)
            n.on_state(State(connected=True,armed=True,mode='LOITER'))
        else:
            n.on_state(GUIDED())
        steps.append(step())
    return steps


def classify(r,step):
    forwarded,out,stage,status=step
    if forwarded:
        return 'forward' if forwarded==1 and out==[tuple(r['cmd'])+(0.,)*4] else 'unexpected'
    if not out:
        return 'silent'
    if all(not any(v) for v in out):
        return 'zero'
    # Distance to the 2 m escape segment, by projection in world coordinates.
    for x,y,*other in out:
        speed=math.hypot(x,y)
        if not (0 < speed <= 1.000001 and not any(other)
                and x*math.cos(r['a'])+y*math.sin(r['a'])<=1e-7):
            return 'invalid_move'
        for a,b in r['points']:
            t=max(0,min(2/speed,(a*x+b*y)/speed**2))
            if math.hypot(a-t*x,b-t*y)<=1:
                return 'blocked_move'
    return 'escape'


def main(out):
    assert_offline()
    for line in (ROOT/'freeze.sha256').read_text().splitlines():
        h,f=line.split('  ',1)
        if hashlib.sha256((project/f).read_bytes()).hexdigest()!=h:
            raise ValueError(f)
    digest=hashlib.sha256()
    for line in stream():
        digest.update(line)
    if digest.hexdigest()!=(ROOT/'plan.sha256').read_text().split()[0]:
        raise ValueError('plan mismatch')
    out.mkdir(parents=True,exist_ok=False)
    totals={}
    with (out/'records.csv').open('x',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(['id','seed','group','expected','actual','passed','observations','error'])
        for line in stream():
            r=json.loads(line)
            expected=r.pop('expected')
            steps,actual,err=[],[],''
            try:
                steps=decide(r)
                actual=[classify(r,steps[0]),classify(r,steps[1]) if len(steps)==2 else None,steps[-1][2]]
                if len(steps)>1 and steps[0][2]!=('' if r['group']=='loss_return' else 'TAKEOVER_REQUESTED'):
                    actual.append('wrong_initial_stage')
            except Exception as ex:
                err=repr(ex)
            ok=actual==expected and not err
            w.writerow([r['id'],r['seed'],r['group'],json.dumps(expected),json.dumps(actual),ok,
                        json.dumps(steps,separators=(',',':')),err])
            for key in (r['group'],'total'):
                c=totals.setdefault(key,Counter())
                c.update(n=1,passed=int(ok),errors=int(bool(err)),
                         restricted_forwarded=int(expected[0]!='forward' and any(s[0] for s in steps)),
                         false_interventions=int(expected[0]=='forward' and not ok))
    assert_offline()
    (out/'summary.json').write_text(json.dumps(totals,indent=2)+'\n')
    for key,c in totals.items():
        print(key,c['passed'],c['n'],c['errors'])
    if totals['total']['passed']!=50000:
        raise SystemExit(1)


if __name__=='__main__':
    main(Path(sys.argv[1]))
