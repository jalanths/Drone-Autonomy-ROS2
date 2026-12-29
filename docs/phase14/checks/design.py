"""Deterministic labelled scene plan without dependencies on drone software."""
import json
import math
from pathlib import Path
import random
ROOT = Path(__file__).resolve().parent
BASE = int((ROOT/'seed.txt').read_text())
GROUPS = ('near_clear','diverging','fresh_jitter','near_block','intercept',
          'blocked_side','dual_stale','loss_return','ack_boundary','clock_latch')


def design():
    for i in range(50000):
        group = GROUPS[i//5000]
        rng = random.Random(BASE+i)
        u = rng.uniform
        a = u(-math.pi, math.pi)
        c, s = math.cos(a), math.sin(a)

        def rotate(x, y):
            return [x*c-y*s, x*s+y*c]

        speed = u(.4,.98)
        cmd = rotate(speed,0.)
        points = [rotate(6,0)]
        track = None
        response, stage = 'forward', ''
        second = None
        sign = rng.choice([-1,1])
        epsilon = 10 ** u(-4,-1.2)
        if group in ('near_clear','near_block'):
            gap = 1 + (epsilon if group=='near_clear' else -epsilon)
            points = [rotate(speed*.4+gap,0)]
            if group=='near_block':
                response = 'zero'
        if group=='diverging':
            # A mover departs laterally from the proposed line of travel.
            points = [rotate(u(2,5), sign*u(1.2,2.4))]
            track = [points[0],rotate(speed+u(.2,.8), sign*u(.6,1.3)),.9]
        if group=='fresh_jitter':
            if i%2==0:
                cmd = [0.,0.]
            points = [rotate(u(1.5,3),u(-.5,.5)) for _ in range(6)]
        if group=='intercept':
            # Both centres reach the same point at time t.
            t = u(2.5,4.7)
            v = sign*u(.85,1.4)
            points = [rotate(t*speed,-t*v)]
            track = [points[0],rotate(0,v),.3]
            response = 'zero'
        if group in ('blocked_side','dual_stale','loss_return'):
            x,y = u(3.9,5.2), u(-.22,.22)
            track = [rotate(x,y),rotate(-u(1.2,1.8),0),1.25]
            points = [rotate(x,y+j/8) for j in range(-10,11)]
            points.append(rotate(0,sign*u(1.15,1.92)))
            if group=='blocked_side':
                cmd, response = [0.,0.], 'escape'
            elif group=='dual_stale':
                response,stage = 'zero','TAKEOVER_REQUESTED'
            else:
                response,second = 'silent','silent'
        if group=='ack_boundary':
            response, second = 'zero','silent'
            stage = 'MANUAL' if i%2==0 else 'FAILSAFE'
        if group=='clock_latch':
            response, second, stage = 'zero','zero','TAKEOVER_REQUESTED'
        yield dict(id=i,seed=BASE+i,group=group,yaw=u(-math.pi,math.pi),a=a,
                   cmd=cmd,points=points,track=track,eps=epsilon,
                   stream=rng.choice(['scan','pose','fusion','costmap']),
                   delta=sign*u(.001,.24),expected=[response,second,stage])


def stream():
    for row in design():
        yield (json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode()


if __name__=='__main__':
    import sys
    sys.stdout.buffer.writelines(stream())
