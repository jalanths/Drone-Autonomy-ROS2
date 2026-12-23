"""Scripted pilot surrogate. Run only inside the isolated SITL loss harness."""
import json
import math
import time
import socket
import struct

from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode
from std_msgs.msg import Bool, String


class Pilot:
    def __init__(self, node, case):
        self.rc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.last_rc = 0.
        self.ready = False
        node.create_subscription(Bool, '/safety/receiver_ready',
                                 lambda m: setattr(self, 'ready', m.data), 1)
        self.case = case
        self.times = {}
        self.states = []
        node.create_subscription(String, '/safety/handover', self.notice, 10)
        node.create_subscription(State, '/mavros/state', self.state, 10)
        self.ack = node.create_publisher(Bool, '/safety/acknowledge', 1)
        self.mode = node.create_client(SetMode, '/mavros/set_mode')

    def notice(self, msg):
        name, reason = msg.data.split(' ', 1)
        if 'stale scan' not in reason:
            raise RuntimeError(reason)
        self.times.setdefault(name, time.monotonic())

    def state(self, msg):
        self.states.append((time.monotonic(), msg.mode, msg.connected, msg.armed))
        if msg.connected and msg.armed and msg.mode == 'LOITER':
            self.times.setdefault('FCU_LOITER', time.monotonic())

    def step(self):
        now = time.monotonic()
        if self.case == 'pilot' and now-self.last_rc >= .02:
            # ArduPilot SITL receiver only. Leave mode and auxiliary channels unchanged.
            age = now-self.times.get('MANUAL', now)
            roll = 1570 if 1.0 < age < 1.8 else 1500
            self.rc.sendto(struct.pack('<8H', roll, 1500, 1500, 1500, 0, 0, 0, 0),
                           ('127.0.0.1', 5501))
            self.last_rc = now
        if self.case != 'silent' and now-self.times.get('TAKEOVER_REQUESTED', now) > .6 and 'ack_sent' not in self.times:
            self.times['ack_sent'] = now
            self.ack.publish(Bool(data=True))
        if (self.case == 'pilot' and now-self.times.get('TAKEOVER_ACKNOWLEDGED', now) > .5
                and self.ready and now-self.times['TAKEOVER_REQUESTED'] < 4 and 'mode_sent' not in self.times):
            self.times['mode_sent'] = now
            self.future = self.mode.call_async(SetMode.Request(custom_mode='LOITER'))

    def verify(self, folder, fired, poses, commands):
        times = self.times
        start = times['TAKEOVER_REQUESTED']
        passed = self.case == 'pilot'
        end = times['MANUAL' if passed else 'FAILSAFE']
        last = poses[-1]
        at = next(p for p in poses if p[0] >= end)
        zero = next(c[0] for c in commands if c[0] >= fired and not any(c[2:]))
        late = [c for c in commands if c[0] > end+.1]
        response = max((p[-1] for p in poses if 1.2 < p[0]-end < 3.), default=0.)
        low = min(p[4] for p in poses if p[0] >= fired)
        high = max(p[4] for p in poses if p[0] >= fired)
        result = dict(min_z=low, max_z=high, response_mps=response,case=self.case, seconds={k: v-fired for k, v in times.items()},
                      remaining_deadline_s=5-(end-start), zero_delay_s=zero-fired,
                      after_transition_xy_m=max(math.dist(p[2:4], at[2:4]) for p in poses if p[0] >= end),
                      final_speed=last[-1], final_mode=self.states[-1][1], late_commands=len(late))
        (folder/'handover.json').write_text(json.dumps(result, indent=2))
        (folder/'fcu.json').write_text(json.dumps(self.states))
        print(result)
        good = (3.5 < low <= high <= 4 and 0 <= start-fired < .6 and 0 <= zero-fired < .6 and last[0]-end > 1
                and last[-1] < .1 and 3.5 < last[4] <= 4
                and not any(any(c[2:]) for c in commands if c[0] >= zero)
                and self.states[-1][2:] == (True, True) and last[0]-self.states[-1][0] < 2
                and ('TAKEOVER_ACKNOWLEDGED' in times) == (self.case != 'silent'))
        if passed:
            good &= (response > .15 and self.states[-1][1] == 'LOITER' and not late and 'FAILSAFE' not in times
                     and start < times['TAKEOVER_ACKNOWLEDGED'] < times['mode_sent'] < times['FCU_LOITER']
                     and times['mode_sent'] < end < start+5)
        else:
            good &= (self.states[-1][1] == 'GUIDED' and len(late) >= 20
                     and 4.8 < end-start < 5.3 and 'MANUAL' not in times)
        if not good:
            raise RuntimeError('Handover verification failed')
