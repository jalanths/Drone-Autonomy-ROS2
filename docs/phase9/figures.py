"""Draw figures from saved values. Uses only the standard library and Matplotlib."""
import json, csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
root=Path(__file__).resolve().parent
def data(f):
    with (root/f).open() as stream:
        return list(csv.reader(stream))[1:]
a=data('crossings.csv')
t=data('transfer.csv')
c=json.loads((root.parent/'phase7/validation-city.json').read_text())
ink='#102f43';teal='#007269';orange='#b0471b';gray='#456177';pale='#d7eae7'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'axes.labelcolor':gray,'text.color':ink,'axes.edgecolor':pale,'xtick.color':gray,'ytick.color':gray})
def new(height):
    f,x=plt.subplots(figsize=(10,height))
    f.subplots_adjust(left=.15,right=.95,top=.81,bottom=.19)
    for s in x.spines.values():s.set_visible(False)
    x.tick_params(length=0,pad=7)
    x.set_axisbelow(True)
    x.grid(axis='x',color='#e1ebef')
    return f,x
def finish(name,title,note):
    f.suptitle(title,x=.04,y=.96,ha='left',fontsize=16,weight='bold')
    f.text(.04,.033,note,fontsize=10,color=gray)
    f.savefig(root/(name+'.png'),dpi=155,facecolor='white')
    plt.close(f)
f,x=new(5.7)
for i,(label,result,key,manual,left,post) in enumerate(t):
    y=10-i
    x.barh(y,5,color=pale,height=.52)
    x.barh(y,float(manual),color=teal,height=.52)
    x.scatter(float(key),y,s=25,marker='D',c=ink,zorder=3)
    x.text(float(manual)+.06,y,f'{float(manual):.3f} s',va='center',size=10)
    x.text(4.9,y,f'{float(left):.3f} s left',va='center',ha='right',size=10)
x.set_yticks(range(11),[r[0]+(' *' if r[1]=='Fail' else '') for r in t[::-1]])
x.set_xticks(range(6));x.set_xlim(0,5.04)
x.axvline(5,color=orange,lw=2)
finish('transfer','Time to manual control  /  5 s deadline','Teal = request to MANUAL. Diamond = alert to key, measured separately. * Recovery observation too short.')
f,x=new(4.6)
names=['original','mirror','blocked','opposite','corridor']
vals=[[float(r[3]) for r in a if r[1]==g] for g in names]
for i,v in enumerate(vals):
    x.scatter(v,[i+1+((k%5)-2)*.052 for k in range(len(v))],s=17,color=ink,zorder=3,alpha=.65)
x.boxplot(vals,vert=False,labels=['Original','Mirror','Blocked side','Opposite','Corridor'],patch_artist=True,whis=(0,100),widths=.57,
          boxprops=dict(facecolor=pale,color=teal),medianprops=dict(color=teal,lw=3),whiskerprops=dict(color=gray),capprops=dict(color=gray))
x.axvline(1.2,color=orange,ls='--');x.set_xlim(1,4.6);x.invert_yaxis()
finish('geometry','Minimum origin gap by geometry  /  metres','20 cases per row. Boxes show middle 50%, bars show medians, whiskers show range. Dashed gate = 1.2 m.')
f,x=new(4.1)
x.hist([float(r[3]) for r in a],bins=[1+.25*i for i in range(15)],color=teal,rwidth=.91)
x.axvline(1.2,color=orange,ls='--');x.set_xticks([1.2,1.5,2,2.5,3,3.5,4,4.5])
x.set_ylabel('Cases');x.yaxis.set_major_locator(MaxNLocator(integer=True))
finish('distribution','Distribution of 100 recorded minima  /  metres','Bin width 0.25 m. The 1.2 m threshold concerns the moving box. Rotor extent is excluded.')
f,x=new(4.7)
for i,r in enumerate(a):
    delta=float(r[4]);x.bar(i,delta,color=teal if delta>0 else orange,width=.86)
    if i in [47,54,97]:
        x.text(i,delta+(.14 if delta>0 else -.17),r[0][-3:],ha='center',va='center',weight='bold')
x.axhline(0,color=gray,lw=1);x.set_ylim(-2.65,3.15);x.set_xlim(-1,101);x.set_ylabel('Gap change (m)')
x.set_xticks([0,20,40,60,80,99],['000','020','040','060','080','099'])
finish('paired','Final minus earlier gap  /  same case IDs','55 larger gaps and 45 smaller gaps. A smaller gap can still meet the 1.2 m gate. Timing varied across runs.')
f,x=new(3.5)
for i,r in enumerate(c):
    s=r['duration_s']
    x.barh(2-i,s/60,height=.52,color=teal)
    x.text(s/60+.4,2-i,f'{s//60}m {s%60:02d}s',va='center')
x.set_xlim(0,30);x.set_yticks([2,1,0],['City 01','City 02','City 03'])
finish('city','Time to complete each mission  /  minutes','Six waypoints, return, landing and disarm in every recorded mission. Durations exclude simulator setup.')
