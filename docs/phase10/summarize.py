"""Describe existing observer samples only. No ROS, model, controller or verdict execution."""
from pathlib import Path
from zipfile import ZipFile
from statistics import median
import csv, json, io
here=Path(__file__).resolve().parent
source=here.parent/'phase7'
cases=json.loads((source/'validation-crossings.json').read_text())['records']
def save(file,fields,rows):
    with (here/file).open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(fields.split())
        w.writerows(rows)
rows=[]
spans=[]
with ZipFile(source/'trajectories.zip') as archive:
    for case in cases:
        name=case['name']
        samples=list(csv.DictReader(io.TextIOWrapper(archive.open(name+'/commands.csv'))))
        labels=[s['latest_status'] for s in samples]
        times=[float(s['seconds']) for s in samples]
        veto=[v.startswith('VETO ') for v in labels]
        starts=[i for i,v in enumerate(veto) if v and (not i or not veto[i-1])]
        for start in starts:
            end=start
            while end+1<len(veto) and veto[end+1]:
                end+=1
            spans.append([name,round(times[start],6),round(times[end],6),end-start+1,
                          round(times[end+1],6) if end+1<len(times) and labels[end+1]=='ACTIVE' else ''])
        # A duration proxy, restricted to short adjacent intervals with two VETO labels.
        adjacent=sum(b-a for a,b,x,y in zip(times,times[1:],veto,veto[1:])
                     if x and y and 0 < b-a <= .100000001)
        long_gaps=sum(b-a>.100000001 for a,b in zip(times,times[1:]))
        rows.append([name,case['kind'],round(case['min_gap'],6),len(samples),sum(veto),
                     labels.count('VETO separation'),len(starts),round(adjacent,6),long_gaps,labels[-1]])
save('observations.csv','case geometry gap_m outputs veto_labels separation_labels veto_sequences adjacent_veto_s gaps_over_100ms last_status',rows)
save('sequences.csv','case first_veto_s last_veto_s samples next_active_s',spans)
groups=[]
for key in ['original','mirror','blocked','opposite','corridor','all']:
    r=[x for x in rows if key=='all' or x[1]==key]
    groups.append([key,len(r),sum(x[3] for x in r),sum(x[4] for x in r),sum(x[5] for x in r),
                   sum(x[6] for x in r),round(median(x[7] for x in r),3),round(median(x[2] for x in r),3),
                   sum(x[9]=='ACTIVE' for x in r),sum(x[8] for x in r)])
save('groups.csv','geometry cases outputs veto_labels separation_labels sequences median_adjacent_s median_gap_m last_active gaps_over_100ms',groups)
