"""Summarize existing observations. No controller, simulator or scorer imports."""
from pathlib import Path
import csv, io, json, statistics as st, zipfile
here = Path(__file__).resolve().parent
p = here.parent / 'phase7'
def read(f):
    return json.loads((p/f).read_text())
def save(name, header, rows):
    with (here/name).open('w', newline='') as out:
        w=csv.writer(out)
        w.writerow(header)
        w.writerows(rows)
old = {r['name']:r for r in read('campaign.json')['crossings']['Seeded crossings']}
records = read('validation-crossings.json')['records']
rows=[]
with zipfile.ZipFile(p/'trajectories.zip') as z:
    for r in records:
        k=r['name']
        with z.open(k+'/commands.csv') as f:
            observed=[float(t['seconds']) for t in csv.DictReader(io.TextIOWrapper(f))
                      if t['latest_status']=='VETO separation']
        rows.append([k,r['kind'],old[k]['min_gap'],r['min_gap'],r['min_gap']-old[k]['min_gap'],
                     r['min_gap']-1.2,observed[0] if observed else '',observed[-1] if observed else ''])
save('crossings.csv',['case','geometry','prior_origin_gap_m','final_origin_gap_m','change_m','above_gate_m',
    'first_observed_separation_s','last_observed_separation_s'],rows)
groups=[]
for g in ['original','mirror','blocked','opposite','corridor','all']:
    part=[r for r in rows if g=='all' or r[1]==g]
    v=[r[3] for r in part]
    a,b,c=st.quantiles(v,n=4,method='inclusive')
    times=[r[6] for r in part if r[6]!='']
    groups.append([g,len(v),min(v),a,b,c,max(v),len(times),st.median(times) if times else '',
                   sum(r[4]>0 for r in part),sum(r[4]<0 for r in part)])
save('geometry.csv',['geometry','n','minimum_m','q1_m','median_m','q3_m','maximum_m','n_with_separation_status',
    'median_first_observed_s','larger_gap_count','smaller_gap_count'],groups)
with (p/'handover/trials.csv').open() as f:
    trials=list(csv.DictReader(f))
timings=[[r['session.trial'],r['outcome'],float(r['display_to_ack_s']),float(r['request_to_manual_s']),
         5-float(r['request_to_manual_s']),float(r['post_recovery_s'])] for r in trials]
save('transfer.csv',['trial','full_exercise','alert_to_key_s','request_to_manual_s','remaining_to_5s','post_recovery_s'],timings)
if __name__=='__main__':
    for r in groups: print(*[round(t,4) if isinstance(t,float) else t for t in r])
    print('Prior minimum, median',min(r[2] for r in rows),st.median(r[2] for r in rows))
    print('Full series medians',*[st.median(r[i] for r in timings) for i in (2,3,4)])
    print('Other examples', min(rows,key=lambda r:r[4]), max(rows,key=lambda r:r[4]))
