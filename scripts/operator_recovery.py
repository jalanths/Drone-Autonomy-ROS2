"""Keyboard and scripted landing exercise confined to the SITL loss harness."""
import json
import os
import select
import struct
import sys
import time

from mavros_msgs.srv import SetMode, CommandLong
from std_msgs.msg import Bool

from handover_trial import Pilot


class Recovery(Pilot):
    def __init__(self, node, case):
        super().__init__(node, case)
        self.stream = node.create_client(CommandLong, "/mavros/cmd/command")
        self.requested = 0.
        self.resume = node.create_publisher(Bool, '/safety/resume', 1)
        self.human = case == 'keyboard'
        self.direction = 0
        self.until = self.display = 0.
        self.done = False
        self.start = None
        self.prompt = ''
        print('Waiting for cruise. Watch for TAKEOVER. No keys needed yet.', flush=True)

    def step(self):
        now = time.monotonic()
        t = self.times
        if self.start is None:
            self.start = now
        key = ''
        if self.human:
            while select.select([sys.stdin], [], [], 0)[0]:
                key = os.read(sys.stdin.fileno(), 1).decode(errors='ignore').lower()
                if key == ' ' and 'display' not in t:
                    print('Early Space ignored. Wait for red and tap again.', flush=True)
        if "display" not in self.times:
            key = ""  # Discard input typed before the prompt.
        if not self.states:
            return
        stamp, mode, connected, armed = self.states[-1]
        fresh = connected and now-stamp < 2
        if armed and not self.ready and now-self.requested > 1 and self.stream.service_is_ready():
            self.requested = now
            self.stream.call_async(CommandLong.Request(command=511, param1=65., param2=50000.))
        prompt = 'Waiting for fault notification'
        if 'TAKEOVER_REQUESTED' in t:
            age = now-t['TAKEOVER_REQUESTED']
            if 'MANUAL' not in t:
                prompt = 'TAKEOVER - stale scan! SPACE to acknowledge and request LOITER'
                if 'ack_sent' not in t and age < 4.8 and (key == ' ' if self.human else age > .65):
                    t['ack_sent'] = now
                    self.ack.publish(Bool(data=True))
                if 'ack_sent' in t:
                    prompt = 'Acknowledged input. Waiting for centred RC and FCU LOITER'
                if ('TAKEOVER_ACKNOWLEDGED' in t and self.ready and fresh and armed
                        and mode == 'GUIDED' and age < 4.8 and 'mode_sent' not in t):
                    t['mode_sent'] = now
                    self.future = self.mode.call_async(SetMode.Request(custom_mode='LOITER'))
                if age > 6:
                    self.done = True
            elif fresh and armed and mode == 'LOITER' and 'land' not in t and 'FAILSAFE' not in t:
                prompt = 'LOITER - tap A or D to steer briefly, then L to land'
                if 'steer' not in t and (key in ('a','d') if self.human else now-t['MANUAL'] > 1):
                    self.direction = -70 if key == 'a' else 70
                    self.until = now+.8
                    t['steer'] = now
                if 'steer' in t:
                    prompt = 'Holding position. L to land'
                if key == 'l' or (not self.human and now-t['MANUAL'] > 6):
                    self.direction = 0
                    t['land'] = now
                    self.future = self.mode.call_async(SetMode.Request(custom_mode='LAND'))
            elif 'land' in t:
                prompt = 'Landing. Waiting for disarm'
                if fresh and mode == 'LAND' and not armed:
                    t.setdefault('disarm', now)
                    prompt = 'DISARMED - R to authorise ground recovery. No automatic takeoff.'
                    if 'resume' not in t and (key == 'r' if self.human else now-t['disarm'] > .6):
                        t['resume'] = now
                        self.resume.publish(Bool(data=True))
                    if 'RECOVERY_RESTART_REQUIRED' in t:
                        prompt = 'Ground recovery confirmed. Restart required.'
                        self.done = now-t['RECOVERY_RESTART_REQUIRED'] > 2
        if now-self.last_rc >= .02 and armed:
            roll = 1500 + (self.direction if now < self.until and mode == 'LOITER' else 0)
            self.rc.sendto(struct.pack('<8H', roll, 1500, 1500, 1500, 0, 0, 0, 0),
                           ('127.0.0.1', 5501))
            self.last_rc = now
        if prompt != self.prompt:
            if self.human and prompt.startswith('TAKEOVER'):
                print('\a\033[1;37;41m PRESS SPACE NOW — TAKEOVER \033[0m', flush=True)
            print(prompt, flush=True)
            self.prompt = prompt
            if prompt.startswith('TAKEOVER'):
                t['display'] = time.monotonic()

    def verify(self, folder, fired, poses, commands):
        t = self.times
        keys = ('TAKEOVER_REQUESTED','display','ack_sent','TAKEOVER_ACKNOWLEDGED',
                'mode_sent','MANUAL','steer','land','disarm','resume','RECOVERY_RESTART_REQUIRED')
        v = [t.get(k, -1) for k in keys]
        end = t.get('MANUAL', 0)
        steer = t.get('steer', 0)
        response = max((p[-1] for p in poses if .2 < p[0]-steer < 2.5), default=0.)
        late = sum(c[0] > end+.1 for c in commands)
        zero = next((c[0] for c in commands if c[0]>=fired and not any(c[2:])), 0)
        ok = (self.done and min(v)>0 and v == sorted(v) and end-t['TAKEOVER_REQUESTED'] < 5
              and t.get('FCU_LOITER', 0)>t['mode_sent'] and response>.15 and not late
              and 0 <= zero-fired < .6 and not any(any(c[2:]) for c in commands if c[0]>=zero)
              and any(t['land'] <= ts < t['disarm'] and m=='LAND' and a for ts,m,_,a in self.states)
              and self.states[-1][1:]==('LAND', True, False) and abs(poses[-1][4])<.25
              and poses[-1][-1]<.1 and poses[-1][0]-v[-1]>1.5)
        result = dict(case=self.case, passed=ok, seconds={k:x-fired for k,x in t.items()},
                      reaction_s=t['ack_sent']-t['display'] if 'ack_sent' in t else None,
                      response_mps=response, late_commands=late, final_z=poses[-1][4])
        (folder/'recovery.json').write_text(json.dumps(result,indent=2))
        (folder/'fcu.json').write_text(json.dumps(self.states))
        print(result, flush=True)
        if not ok:
            raise RuntimeError('Incomplete takeover or ground recovery')
