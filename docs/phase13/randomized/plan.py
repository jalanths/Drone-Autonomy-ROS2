"""Pre-labelled scenario generator. No imports from the system under test."""
import json
import random
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SEED = int((ROOT / 'seed.txt').read_text())
# Category, trials per variant, variant names.
DESIGN = [
    ('safe', 300, 'hover forward lateral receding'),
    ('safe', 400, 'outside noisy'),
    ('collision', 500, 'in_path oblique closing_small closing_face'),
    ('sensor', 300, 'scan pose costmap clock fusion'),
    ('invalid', 100, 'overspeed vertical yaw roll pitch nan infinity stale future wrong_frame'),
    ('blocked', 250, 'left right both trapped'),
    ('takeover', 200, 'requested acknowledged timeout confirmed uncentred'),
    ('authority', 250, 'heartbeat command disconnected disarmed other_mode old_state'),
]


def plan():
    n = 0
    for group, count, variants in DESIGN:
        for variant in variants.split():
            for i in range(count):
                seed = SEED + n
                rng = random.Random(seed)
                def u(a, b):
                    return round(rng.uniform(a, b), 6)

                sign = rng.choice([-1, 1])
                speed = u(.35, .94)
                vx, vy = speed, 0.
                # All geometry below is in world coordinates, centred on the vehicle.
                # Put a distant return into clear scenes, vary yaw independently.
                points = [[u(5, 10), u(-2, 2)]]
                expected = 'zero'
                transfer = ''
                track = None
                delay = 0.
                combined = (group in ('sensor', 'authority', 'takeover') and i % 2 == 1)
                if group == 'safe':
                    expected = 'forward'
                    if variant == 'hover':
                        vx = 0.
                    elif variant == 'lateral':
                        vx, vy = 0., speed * sign
                    elif variant == 'receding':
                        # Faster than the vehicle, with increasing longitudinal separation.
                        track = [u(2.8, 6), u(-.4, .4), speed + u(.45, 1.4), u(.7, 1.2)]
                        points = [track[:2]]
                    elif variant == 'outside':
                        # Even at full 0.4 s look-ahead the axial gap exceeds 1 m.
                        points = [[1 + .4 * speed + u(.002, .4), u(-.1, .1)]]
                    elif variant == 'noisy':
                        points = [[u(1.45, 1.65), u(-.3, .3)] for _ in range(12)]
                if group == 'collision' and variant in ('in_path', 'oblique'):
                    # Point within the 1 m boundary at t=0.4 s by construction.
                    points = [[.4 * speed + u(.91, .99), u(-.05, .05)]]
                    if variant == 'oblique':
                        vx, vy = .6 * speed, sign * .8 * speed
                        points = [[.6 * points[0][0], sign * .8 * points[0][0]]]
                if variant == 'closing_small':
                    # Head-on collision within five seconds with a small obstacle.
                    track = [u(2.1, 4), u(-.15, .15), -u(.8, 1.6), u(.2, .45)]
                    points = [track[:2]]
                if group == 'blocked' or variant == 'closing_face' or combined:
                    # An incoming plane intersects hover within 2.2 to 4.7 s.
                    track = [u(4.1, 5.1), u(-.32, .32), -u(1.1, 1.85), u(.95, 1.5)]
                    x, y, _, radius = track
                    points = [[x, y + radius * j / 10] for j in range(-10, 11)]
                    if not combined:
                        vx = 0.
                        expected = 'escape'
                    if group == 'blocked':
                        if variant != 'right':
                            points.append([0., u(1.15, 1.95)])
                        if variant != 'left':
                            points.append([0., -u(1.15, 1.95)])
                        if variant == 'trapped':
                            points.append([-u(1.15, 1.95), 0.])
                            expected, transfer = 'zero', 'TAKEOVER_REQUESTED'
                if group == 'sensor':
                    delay = dict(scan=.19, pose=.5, costmap=2., clock=.5, fusion=.35)[variant] + u(.001, .8)
                    transfer = 'TAKEOVER_REQUESTED'
                if group == 'invalid':
                    transfer = 'TAKEOVER_REQUESTED'
                    delay = u(.002, .8)
                if group == 'takeover':
                    transfer = dict(requested='TAKEOVER_REQUESTED', acknowledged='TAKEOVER_ACKNOWLEDGED',
                                    timeout='FAILSAFE', confirmed='MANUAL', uncentred='FAILSAFE')[variant]
                    delay = u(5.001, 6.) if variant == 'timeout' else u(.05, 4.98)
                    if variant in ('confirmed', 'uncentred'):
                        expected = 'silent'
                if group == 'authority':
                    if variant in ('heartbeat', 'command'):
                        transfer = 'TAKEOVER_REQUESTED'
                        delay = u(.351, 1.1)
                    else:
                        expected = 'silent'
                        delay = u(3.001, 4.)
                yield dict(id=n, seed=seed, group=group, variant=variant, combined=combined,
                           intent=[vx, vy], delay=delay, yaw=u(-3.14, 3.14), z=u(1.1, 3.6),
                           phase=rng.choice(['MISSION', 'RETRACE']), points=points, track=track,
                           expected=expected, transfer=transfer)
                n += 1
    assert n == 10000


def stream():
    for item in plan():
        yield (json.dumps(item, sort_keys=True, separators=(',', ':')) + '\n').encode()


if __name__ == '__main__':
    import sys
    sys.stdout.buffer.writelines(stream())
