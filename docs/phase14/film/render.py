"""Render a silent, captioned three-minute film from archived simulation evidence.
Run at project root with PIL, NumPy, OpenCV and GStreamer's x264enc and mp4mux.
"""
import csv
import io
import json
import subprocess
import zipfile
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

cv2.setNumThreads(1)
BASE = Path('docs/phase14')
FPS = 12
NAVY, LIGHT, TEAL, GOLD, SOFT, GRID = '#092235','#f6fbff','#80eed3','#ffbf76','#bcd2df','#224457'


@lru_cache(None)
def font(size, bold):
    face = 'DejaVuSans' + ('-Bold' if bold else '')
    return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/'+face+'.ttf', size)


def label(x, y, txt, size=25, color=LIGHT, bold=False, limit=None):
    while draw.textlength(txt, font=font(size,bold)) > (limit or 1216-x):
        size -= 1
    if size < 16:
        raise ValueError(txt)
    draw.text((x,y),txt,font=font(size,bold),fill=color)


def card(kicker, title, footer='SIMULATION ONLY     /     NO PHYSICAL AIRCRAFT'):
    global im, draw
    im = Image.new('RGB', (1280,720), NAVY)
    draw = ImageDraw.Draw(im)
    label(64,42,kicker,20,TEAL,True)
    label(64,89,title,46,LIGHT,True)
    draw.line((64,635,1216,635),GRID,2)
    label(64,659,footer,18,SOFT,True)
    label(1064,659,'JALANTH S',18,TEAL,True)


def title():
    card('01    /    ROS 2     +     ARDUPILOT SITL     +     GAZEBO','When hovering becomes unsafe')
    label(64,208,'The mission requests a hover.',34)
    label(64,269,'An obstacle keeps moving.',34,GOLD,True)
    label(64,365,'A separate supervisor checks the velocity before MAVROS.',30)
    label(64,415,'It can replace a hazardous hover with a checked escape.',30)
    label(64,552,'JALANTH S    /    PES UNIVERSITY College    /    Individual entry',22,TEAL)
    yield from hold(10)


def historic():
    cap = cv2.VideoCapture('docs/phase8/FlightBrief.mp4')
    if cap.get(cv2.CAP_PROP_FPS) != FPS:
        raise ValueError('Source video frame rate')
    for n in range(49*FPS):
        ok, frame = cap.read()
        if not ok:
            raise ValueError('Source video truncated')
        if n >= 7*FPS:
            yield cv2.cvtColor(frame,cv2.COLOR_BGR2RGB).tobytes()
    cap.release()


def hold(seconds):
    buf = im.tobytes()
    for _ in range(FPS*seconds):
        yield buf


def operator():
    trials = list(csv.DictReader(open('docs/phase7/handover/trials.csv')))
    assert len(trials)==11 and sum(t['outcome']=='Pass' for t in trials)==10
    card('02    /    FINAL CONTROLLER     •     28 DECEMBER','11 transfers within the five-second deadline')
    for x in range(6):
        px = 176+112*x
        draw.line((px,200,px,564),GRID,2)
        label(px-9,165,str(x)+' s',18,SOFT)
    for i,t in enumerate(trials):
        y=207+32*i
        dt=float(t['request_to_manual_s'])
        color=TEAL if t['outcome']=='Pass' else GOLD
        label(77,y-5,t['session.trial'],18,SOFT)
        draw.rectangle((176,y,176+dt*112,y+14),color)
        label(190+dt*112,y-5,f'{dt:.3f} s',17,color)
    draw.line((736,198,736,564),GOLD,3)
    label(795,202,'10 of 11 full exercises',30,TEAL,True)
    label(795,285,'Trial 1.2 transferred control,',24)
    label(795,325,'landed and disarmed.',24)
    label(795,403,'Only 1.270 s of recovery',24,GOLD)
    label(795,443,'was recorded. The protocol',24)
    label(795,483,'required more than 1.5 s.',24)
    label(64,582,'Request to MANUAL    /    One prepared operator using a keyboard and countdown',21,SOFT)
    yield from hold(16)


def walk(key,name,note,archive):
    rows = json.loads((BASE/'flight/results.json').read_text())['attempts']
    row = next(r for r in rows if r['name']==key and r['passed'] is not None)
    motion=np.loadtxt(io.BytesIO(archive.read(key+'/motion.csv')),delimiter=',')
    gap=np.linalg.norm(np.maximum(np.abs(motion[:,1:4]-motion[:,4:])-1.5,0),axis=1)
    assert abs(gap.min()-row['gap'])<1e-6
    for frame in range(16*FPS):
        j=np.abs(motion[:,0]-frame/FPS).argmin()
        card('03    /    RECORDED FLIGHT     •     '+key.upper(),name,'TOP VIEW     /     MOVING BOX AND DRONE ORIGIN     /     GAZEBO')
        def xy(x,y):
            return int(332+x*19),int(467-y*19)
        draw.rounded_rectangle((64,167,600,623),12,'#0e3049')
        for i in range(-12,13,2):
            draw.line([xy(i,-8),xy(i,14)],GRID)
        for i in range(-8,15,2):
            draw.line([xy(-13,i),xy(13,i)],GRID)
        for w in row['walls']:
            draw.line([xy(w,-8),xy(w,8)],SOFT,4)
        for k,col in [(4,GOLD),(1,TEAL)]:
            draw.line([xy(*p) for p in motion[:j+1,k:k+2]],col,3)
        t,x,y,z,bx,by,bz=motion[j]
        draw.rectangle([xy(bx-1.5,by+1.5),xy(bx+1.5,by-1.5)],'#865128',GOLD,3)
        u,v=xy(x,y)
        draw.ellipse([u-7,v-7,u+7,v+7],TEAL,LIGHT,2)
        draw.line((83,588,178,588),LIGHT,3)
        label(83,555,'5 m',18)
        label(654,173,'●   Drone origin',22,TEAL,True)
        label(905,173,'■   Crossing box',22,GOLD,True)
        label(654,235,note[0],24)
        label(654,274,note[1],24)
        label(654,343,'Recorded time',21,SOFT)
        label(936,343,'Current gap',21,SOFT)
        label(654,378,f'{t:.2f} s',35,LIGHT,True)
        label(936,378,f'{gap[j]:.3f} m',35,LIGHT,True)
        label(654,473,f"Minimum origin gap    {gap.min():.3f} m",27,TEAL,True)
        label(654,524,'Gate 1.2 m   /   Rotor extent excluded',21,SOFT)
        label(654,569,'Walls are grey. All distances use the 3D trace.',19,SOFT)
        yield im.tobytes()


def summary():
    acc=json.loads((BASE/'accounting.json').read_text())
    card('04    /    FROZEN SCENARIOS','500 planned crossings across three settings')
    for i,(key,m) in enumerate(acc['groups'].items()):
        y=240+68*i
        for x,h,v in [(64,'Setting',key.title()),(335,'First passes',str(m['first_passes'])),
                      (560,'Final / planned',f"{m['passed']} / {m['planned']}"),
                      (815,'Contacts',str(m['contacts'])),(1020,'Min. gap',f"{m['minimum']:.3f} m")]:
            if not i: label(x,182,h,20,SOFT)
            label(x,y,v,28,TEAL if not i else LIGHT,True)
    label(64,538,f"{acc['attempts']} attempts    /    {acc['incomplete_attempts']} incomplete    /    {acc['groups']['all']['missing']} unresolved inputs",25,GOLD)
    label(64,590,'Known simulation families. Counts do not establish real-world collision risk.',21,SOFT)
    yield from hold(16)
    check=json.loads((BASE/'checks/summary.json').read_text())
    assert check['total']['passed']==50000
    card('05    /    CALLBACK CHECKS','What happens when two faults coincide?')
    label(64,188,'50,000 / 50,000',56,TEAL,True)
    label(64,284,'Synthetic software checks across ten groups. No additional flights.',26)
    for y,l,r in [(362,'Stale signal + closing obstacle','Hold and request takeover'),
                  (430,'Lost authority + stale sensing','Stop autonomous output'),
                  (498,'Clock reset + old heartbeat','Keep the hold after recovery')]:
        label(64,y,l,26,SOFT)
        label(650,y,r,26,LIGHT,True)
    label(64,577,'Inputs enter after perception. The transport layer is simulated.',22,GOLD)
    yield from hold(16)
    card('06    /    EVIDENCE','A public benchmark and an offline replay')
    label(64,204,'37 / 37 hazards stopped',34,TEAL,True)
    label(650,204,'11 / 11 safe actions allowed',34,TEAL,True)
    label(64,285,'Drawerrr’s public set tests a separate adapter. Its six drone cases are all hazards.',25)
    label(64,366,'The example rule guard also passed. No private cases were available.',25,SOFT)
    label(64,460,'Reproduce the flight verdicts from the recorded traces.',28)
    label(64,525,'Open docs/phase14/reproduction in the extracted project.',25,GOLD)
    yield from hold(16)
    card('07    /    BOUNDARIES','What the evidence leaves open')
    for y,a,b in [(210,'Physical clearance','The origin gap excludes rotors and navigation error.'),
                  (305,'Human performance','One prepared operator cannot represent other pilots.'),
                  (400,'Authorization','The supervisor assumes trusted ROS publishers.')]:
        label(64,y,a,25,TEAL,True)
        label(418,y,b,25)
    label(64,555,'JALANTH S    /    PES UNIVERSITY College    /    Simulation only',26)
    yield from hold(16)


def film():
    yield from title()
    yield from historic()
    yield from operator()
    with zipfile.ZipFile(BASE/'flight/traces.zip') as archive:
        yield from walk('p000','Footpath  /  Open space',('The box represents a moving hazard.','Its path includes a delay and pause.'),archive)
        yield from walk('p001','Courtyard  /  Two walls',('Walls constrain the available escape.','Watch the motion along the corridor.'),archive)
        yield from walk('p002','Delivery  /  Before descent',('An obstruction crosses the approach.','This test ends before descent.'),archive)
    yield from summary()


if __name__=='__main__':
    dest=BASE/'film'/'Review.mp4'
    pipe=('gst-launch-1.0 -q fdsrc fd=0 ! rawvideoparse format=rgb width=1280 height=720 framerate=12/1 ! '
          'videoconvert ! video/x-raw,format=I420 ! x264enc threads=1 speed-preset=veryfast bitrate=1200 '
          'key-int-max=24 ! mp4mux faststart=true ! filesink location='+str(dest))
    with subprocess.Popen(pipe.split(),stdin=subprocess.PIPE) as q:
        for n,buf in enumerate(film(),1):
            q.stdin.write(buf)
        q.stdin.close()
        if q.wait() or n!=180*FPS:
            raise RuntimeError('Incomplete film')
    print(n,'frames rendered')
