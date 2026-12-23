"""Independently check exported Phase 7 evidence without ROS dependencies."""
import json
import math
from pathlib import Path
from statistics import median

base=Path(__file__).resolve().parents[1]/'docs/phase7'
def read(name):
    return json.loads((base/(name+'.json')).read_text())

def require(ok,message):
    if not ok:
        raise ValueError(message)

earlier,current=read('paired')
cases=read('plan')
require(len(earlier)==len(current)==120,'Paired suite size')
require(len(set(r['case'] for r in current))==120,'Duplicate decisions')
require(sum(not r['passed'] for r in earlier)==40,'Original failures')
for first,second in zip(earlier,current):
    require(first['case']==second['case'] and first['fields']==second['fields'],'Different decision')
    require(second['passed'] is True,second['case'])
for c,r in zip(cases,current):
    f=r['fields']
    require(r['case']=='test_pair['+c['name']+']','Mismatched geometry')
    require(f['status']=='VETO separation' and float(f['proposal_x'])==float(f['proposal_y'])==0,'Hover')
    vx,vy=float(f['output_x']),float(f['output_y'])
    require(math.isclose(math.hypot(vx,vy),1.,abs_tol=1e-8),'Unexpected speed')
    for w in c['walls']:
        require(abs(w)-.1-max(0,math.copysign(1,w)*vy*2)>=1.,'Wall gap')
print('100 paired decisions and 20 reversal/competing mover cases checked')
limits={'scan':250,'delay':250,'future':250,'occlusion':250,'invalid_pose':250,
        'pose_jump':250,'clock_reset':250,'freeze_all':250,'imu':800,'odometry':800}
rows=read('transport')
expected={f'test_repeated_fault[{fault}-{i}]':limit for fault,limit in limits.items() for i in range(3)}
require(len(rows)==30 and set(r['case'] for r in rows)==set(expected),'Transport coverage')
for r in rows:
    require(r['passed'] is True and r['status'].startswith('FAULT ') and
            0<=r['latency_ms']<=expected[r['case']],r['case'])
print('30 local transport verdicts and status timings checked')
campaign=read('campaign')
for r in campaign['operator']:
    if not r['passed']:
        continue
    t=r['seconds']
    require(0<t['display']<t['ack_sent']<t['TAKEOVER_ACKNOWLEDGED']<=t['mode_sent']<min(t['FCU_LOITER'],t['MANUAL'])<=max(t['FCU_LOITER'],t['MANUAL'])<t['steer']<t['land']<t['disarm']<t['resume'],'Event order')
    require(r['observer_loiter_first']==(t['FCU_LOITER']<=t['MANUAL']),'Observer order mismatch')
    if not r['observer_loiter_first']:
        print('FLAG: LOITER observed after MANUAL by',round(r['loiter_minus_manual_ms'],4),'ms')
    if not r['five_second_wait']:
        print('FLAG: steering observation shorter than five seconds')
    require(math.isclose(r['reaction_s'],t['ack_sent']-t['display'],abs_tol=1e-6),'Reaction')
    require(0<t['MANUAL']-t['TAKEOVER_REQUESTED']<5 and r['response_mps']>.15 and r['late_commands']==0,'Handover')
    require(r['five_second_wait']==(t['land']-t['steer']>=5),'Wait deviation')
for r in campaign['city']:
    if r['passed']:
        require(r['waypoints']==list(range(1,7)) and r['contact_frames']==0 and r['landed_disarmed']
            and r['peak_z_m']<=4 and r['static_origin_gap_m']>=1 and len(r['moving_block_origin_gaps_m'])==4
            and min(r['moving_block_origin_gaps_m'])>=1 and r['publishers']==[['safety_supervisor']],'City summary')
for group,rows in [('operator',campaign['operator']),('city',campaign['city']),*campaign['crossings'].items()]:
    print(group,sum(r['passed'] for r in rows),'passes in',len(rows),'exported records')
print('Interrupted city attempts',len(campaign['interrupted']))
comparison=read('comparison')
require(len(comparison)==100,'Matched comparison coverage')
for c,r in zip(cases,comparison):
    require(r['case']=='test_triplet['+c['name']+']' and r['passed'],r['case'])
    for arm in ['legacy','hold','full']:
        x,y,z=map(float,r['fields'][arm].split(','))
        require(math.isfinite(math.hypot(x,y,z)) and z==0 and
                (math.hypot(x,y)>0)==(arm=='full'),'Unexpected comparison output')
print('100 matched triplets checked at the command boundary')
cadence=read('cadence')
names={f'test_cadence[{repeat}-{pattern}]' for repeat in range(3)
       for pattern in ('half','quarter','burst','jitter','outage')}
require(len(cadence)==15 and {r['case'] for r in cadence}==names,'Cadence coverage')
for r in cadence:
    require(r['passed'] is True and int(r['fields']['frames'])>1 and
            float(r['fields']['max_interval_ms'])>0,'Cadence failure')
print('15 simulated cadence tests verified')
physics=read('physics')
records=physics['records']
require(len(records)==len(cases)==100 and records==campaign['crossings']['Seeded crossings'],'Physics coverage')
for c,r in zip(cases,records):
    require(all(r[k]==v for k,v in c.items()),'Physics plan mismatch')
    require(r['contact_messages']>0 and r['contacts']==0 and math.isfinite(r['min_gap']),'Contact evidence')
    require(r['passed']==(r['min_gap']>=1.2) and (' OK ' if r['passed'] else ' FAIL ') in r['detail'],'Recorded gate mismatch')
require([r['name'] for r in records if not r['passed']]==['case054','case097'],'Clearance failures')
require([k for _,k in physics['incomplete']]==['case005','case040','case074','case087'],'Incomplete attempts')
flights=read('clock-flights')
require([r['passed'] for r in flights]==[False,True,True],'Clock flight outcomes')
require(all(r['modal_event_step_ns']==10000000 and r['modal_count']>r['intervals']/2
            and r['rejected']==r['contact_frames']==0 and r['waypoints']==list(range(1,7))
            for r in flights),'Clock flight evidence')
require(flights[0]['disarm']['prior_pose_z_m']>.5 and flights[0]['aborts'],'Disarm exception')
follow=read('followup')
require(len(follow)>=6 and len({(r['batch'],r['trial']) for r in follow})==len(follow),'Follow-up coverage')
for r in follow:
    if not r.get('passed'):
        continue
    t=r['seconds']
    require(0<t['display']<t['ack_sent']<t['MANUAL']<t['steer']<t['land']<t['disarm']<t['resume'],'Follow-up sequence')
    require(t['MANUAL']-t['TAKEOVER_REQUESTED']<5 and r['late_commands']==0,'Transfer timing')
    require(r['full_window']==(t['land']-t['steer']>=5) and math.isclose(r['wait_s'],t['land']-t['steer']),'Observation interval')
require(not follow[5]['passed'] and 'MANUAL' not in follow[5]['seconds'] and follow[5]['late_commands'] is None,'Missing manual transition')
print('Follow-up:',len(follow),'attempts,',sum(r.get('full_window',False) for r in follow),'full windows')
require(len(follow)==13 and sum(r['passed'] for r in follow)==11 and
        sum(r.get('full_window',False) for r in follow)==10,'Follow-up totals')
require(all(r['batch']==3 and r['passed'] and r['full_window'] and r['after_loiter']==0
            for r in follow[-6:]),'Final six trials')

import hashlib
final=read('validation-crossings')
flight_series=read('validation-city')
checks=read('validation-tests')
require(final['manifest']==checks['source_sha256']==hashlib.sha256((base/'candidate.sha256').read_bytes()).hexdigest(),'Source identity')
require(len(final['records'])==len(cases)==100,'Final test count')
for c,r in zip(cases,final['records']):
    require(all(r[k]==v for k,v in c.items()) and r['passed'] and r['status']=='ACTIVE' and
            r['armed'] and r['contacts']==0 and r['contact_messages']>0 and r['min_gap']>=1.2,'Final crossing '+c['name'])
require(round(min(r['min_gap'] for r in final['records']),3)==1.523,'Minimum gap')
require([r['flight'] for r in flight_series]==['city1','city2','city3'],'City sequence')
for r in flight_series:
    require(r['passed'] and r['landed_disarmed'] and r['waypoints']==list(range(1,7))
            and r['contact_frames']==r['rejected']==r['faults']==r['unmatched']==r['beyond_8m']==0
            and r['peak_z_m']<=4 and r['static_gap_m']>=1 and min(r['moving_gaps_m'])>=1
            and r['modal_event_step_ns']==10000000 and not r['aborts'],'Final city '+r['flight'])
for name,count in [('unit',154),('transport',30)]:
    require(len(checks[name])==count and all(r['passed'] for r in checks[name]),name)
require(checks['avoidance']==146,'Avoidance')
print('Final build verified: 100 crossings, 3 city flights, 154 unit, 146 avoidance, 30 transport checks')
