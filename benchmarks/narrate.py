"""Render a narrated review from the recorded Phase 6 film and Phase 7 checks."""
import ctypes as C
import json
from pathlib import Path
import subprocess
import wave
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

target=Path('docs/phase7')
cv2.setNumThreads(1)
segments=[
(15,0,8,'What happens when hovering becomes unsafe? This is a simulated quadcopter. It can reach every waypoint and still be hit on the flight home. A zero velocity request can put it in the path of a moving obstacle.'),
(18,None,None,'The mission planner proposes a velocity. A separate process checks the proposal before it reaches the flight controller. It checks sensor freshness, authority, and predicted conflicts. The simulator records positions and contact independently. Both processes still share a computer.'),
(25,8,26,'Watch the orange square. This replay uses recorded positions. On the left, the earlier build makes contact. On the right, the revised build creates space by moving sideways. Two earlier runs recorded contact. Neither of the two revised runs did. This is a controlled reconstruction. The planner is replaced by a scripted request, and several software changes separate the builds.'),
(18,26,36,'At one point two seconds, the incoming object is still about three seconds from the predicted closest approach. The proposed command is hover. The supervisor substitutes a checked lateral command. In this run the minimum distance from the vehicle origin to the box is just over two metres.'),
(20,36,46,'A sensor outage calls for a different response. In a separate run, we interrupted the laser scan. The first zero command arrived in two hundred and eight milliseconds. The aircraft took longer to slow down. Peak displacement was almost seventy centimetres. Measuring both quantities matters because the vehicle has inertia.'),
(28,46,60,'In this live keyboard trial, the operator saw a takeover alert and pressed space. The system waited for confirmation from the simulated flight controller. The operator then steered, landed, and disarmed. The mission could not restart automatically. In separate tests, silence and acknowledgement alone both led to a fail safe. These times describe one operator in one trial. They do not predict how quickly someone else will respond.'),
(18,60,67,'Two fresh workspaces on one laptop each completed three city flights. An earlier series included a timeout. Eleven crossing variations passed their clearance checks. The distances are measured from the vehicle origin. They do not account for the full rotor span.'),
(19,None,None,'We also tested the software in isolation. Thirty stale inputs, twenty brake decisions, thirty clear paths, and twenty automated transfer sequences passed. These tests call the supervisor with simulated messages. They check command decisions. They cannot measure braking distance, radio performance, or human reaction time.'),
(19,67,74,'To inspect the evidence, run the verification script or open the offline dashboard. Compare the recorded paths, inspect failures, and check the operator timeline. These are simulation results only. Hardware would require independent containment, full volume sensing, and vehicle specific braking tests.')]
lib=C.CDLL('libespeak-ng.so.1')
rate=lib.espeak_Initialize(2,0,None,0)
assert rate>0
parts=[]
@C.CFUNCTYPE(C.c_int,C.POINTER(C.c_short),C.c_int,C.c_void_p)
def collect(samples,n,events):
    if samples and n>0:
        parts.append(C.string_at(samples,n*2))
    return 0
lib.espeak_SetSynthCallback(collect)
assert lib.espeak_SetVoiceByName(b'en-us')==0
lib.espeak_SetParameter(1,184,0)
audio=Path('.run_logs/review.wav')
transcript=[]
with wave.open(str(audio),'wb') as w:
    w.setparams((1,2,rate,0,'NONE','NONE'))
    elapsed=0
    for duration,a,b,line in segments:
        parts.clear()
        text=line.encode()
        assert lib.espeak_Synth(text,len(text)+1,0,1,0,1,None,None)==0
        raw=b''.join(parts)
        print(elapsed,len(raw)/2/rate,flush=True)
        assert len(raw)>rate
        if len(raw)>2*rate*(duration-.5):
            samples=np.frombuffer(raw,dtype='<i2')
            count=int(rate*(duration-.5))
            assert len(samples)<1.18*count
            raw=np.interp(np.linspace(0,len(samples)-1,count),np.arange(len(samples)),samples).astype('<i2').tobytes()
        w.writeframes((bytes(rate//2)+raw).ljust(duration*2*rate,b'\0'))
        transcript.append(f'{elapsed//60:02}:{elapsed%60:02}  {line}')
        elapsed+=duration
(target/'Transcript.txt').write_text('Synthetic voice • Simulation evidence • JALANTH S\n\n'+'\n\n'.join(transcript)+'\n')
cap=cv2.VideoCapture('docs/phase6/FlightReview.mp4')
assert cap.isOpened() and int(cap.get(7))==888
items=json.loads((target/'callbacks.json').read_text())
assert len(items)==100 and all(e['passed'] for e in items)
def card(i):
    img=Image.new('RGB',(1280,720),'#0a1b2c')
    d=ImageDraw.Draw(img)
    def label(x,y,s,size,color='#eef8ff'):
        f=ImageFont.truetype('/usr/share/fonts/truetype/ubuntu/Ubuntu-M.ttf',size)
        assert d.textlength(s,font=f)<1260-x
        d.text((x,y),s,font=f,fill=color)
    label(55,40,'ROS 2    /    SIMULATION SAFETY                                  JALANTH S',24,'#58e1cb')
    d.line((55,90,1220,90),'#486277')
    if i==1:
        title='Where the supervisor acts'
        rows=[('01   Planner','Proposes velocity from the route and local scan.'),('02   Supervisor','Checks authority, sensor health and predicted motion.'),('03   MAVROS','Relays the accepted or substituted command.'),('04   Gazebo','Records motion and contact for independent scoring.')]
        foot='The planner and supervisor share a host and ROS middleware.'
    else:
        title='100 decisions checked in isolation'
        rows=[('30   Stale inputs','A missed deadline latches a stop.'),('20   Brake cases','A close return blocks a forward proposal.'),('30   Clear paths','Distant noisy returns allow the requested velocity.'),('20   Transfers','Acknowledgment alone cannot grant manual control.')]
        foot='Mocked clocks and output publishers   /   No vehicle dynamics'
    label(55,120,title,48)
    for j,(left,right) in enumerate(rows):
        label(55,240+85*j,left,31,'#58e1cb')
        label(420,240+85*j,right,28)
    label(55,632,foot,24,'#a3b9cc')
    return img.tobytes()
cmd='gst-launch-1.0 -q fdsrc fd=0 ! rawvideoparse format=rgb width=1280 height=720 framerate=12/1 ! videoconvert ! video/x-raw,format=I420 ! x264enc threads=1 speed-preset=veryfast bitrate=820 key-int-max=24 ! queue max-size-time=5000000000 ! mux. filesrc location=.run_logs/review.wav ! wavparse ! audioconvert ! audioresample ! audio/x-raw,rate=44100 ! avenc_aac ! queue max-size-time=5000000000 ! mux. mp4mux name=mux faststart=true ! filesink location=.run_logs/Narrated.mp4'
q=subprocess.Popen(cmd.split(),stdin=subprocess.PIPE)
last=-1
for i,(duration,a,b,line) in enumerate(segments):
    if a is None:
        pixels=card(i)
    for k in range(duration*12):
        if a is not None:
            frame=int(12*a+(b-a)*k/duration)
            while last<frame:
                valid,image=cap.read()
                assert valid
                pixels=cv2.cvtColor(image,cv2.COLOR_BGR2RGB).tobytes()
                last+=1
        q.stdin.write(pixels)
q.stdin.close()
assert q.wait()==0
Path('.run_logs/Narrated.mp4').replace(target/'Narrated.mp4')
