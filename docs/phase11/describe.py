"""Summarise archived observations. No verdict logic, ROS calls or model execution."""
from pathlib import Path
from zipfile import ZipFile
import csv,json,io,statistics as st,math
here=Path(__file__).resolve().parent
docs=here.parent
def read(path):
    with (docs/path).open() as stream:return list(csv.DictReader(stream))
def save(name,rows):
    with (here/name).open('w') as stream:
        w=csv.DictWriter(stream,fieldnames=rows[0],lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
obs={r['case']:r for r in read('phase10/observations.csv')}
plan={r['name']:r for r in json.loads((docs/'phase7/plan.json').read_text())}
cases=[]
for r in read('phase9/crossings.csv'):
    k=r['case']
    p=plan[k]
    cases.append(dict(id=k[4:],group=r['geometry'],gap=float(r['final_origin_gap_m']),before=float(r['prior_origin_gap_m']),delta=float(r['change_m']),veto=100*int(obs[k]['veto_labels'])/int(obs[k]['outputs']),multiplier=p['speed'],offset=p['offset']))
save('cases.csv',cases)
summary=[]
for g in ['all','original','mirror','blocked','opposite','corridor']:
    rows=[r for r in cases if g=='all' or r['group']==g]
    for field in ['gap','delta','veto','multiplier','offset']:
        x=[r[field] for r in rows]
        q=st.quantiles(x,n=100,method='inclusive')
        summary.append(dict(group=g,measure=field,n=len(x),low=min(x),p05=q[4],p25=q[24],median=st.median(x),p75=q[74],p95=q[94],high=max(x)))
save('distribution.csv',summary)
tracks={}
with ZipFile(docs/'phase7/trajectories.zip') as z:
    for k in ['031','054','097']:
        def stream(name):return io.TextIOWrapper(z.open('case'+k+'/'+name+'.csv'))
        motion=[list(map(float,row)) for row in csv.reader(stream('motion'))]
        data=[]
        for row in csv.DictReader(stream('commands')):
            t=float(row['seconds'])
            u,x,y,h,a,b,c=min(motion,key=lambda m:abs(m[0]-t))
            gap=math.hypot(*[max(0,abs(v)-1.5) for v in (x-a,y-b,h-c)])
            data.append(dict(t=t,pose_s=u,status=row['latest_status'],out_x=float(row['enu_x']),out_y=float(row['enu_y']),out_z=float(row['enu_z']),drone_x=x,drone_y=y,alt=h,block_x=a,block_y=b,block_z=c,gap=gap))
        save('trace'+k+'.csv',data)
        tracks[k]=[{a:round(b,5) if isinstance(b,float) else b for a,b in item.items()} for item in data]
(here/'records.js').write_text('const cases='+json.dumps(cases)+';\nconst tracks='+json.dumps(tracks)+';\n')
