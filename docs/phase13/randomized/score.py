"""Independent output rules. Uses no ROS, simulator or controller functions."""
import math


def clear_route(output, points):
    # Solve line/circle intersection from first principles for a two metre ray.
    x, y, *rest = output
    speed = math.hypot(x, y)
    if not (0 < speed <= 1.000001 and x <= 1e-8 and not any(rest)):
        return False
    for px, py in points:
        # Roots of |t*output - point|^2 = 1.
        a = speed * speed
        b = -2 * (px*x + py*y)
        c = px*px + py*py - 1.
        d = b*b - 4*a*c
        if d >= 0 and (-b + math.sqrt(d))/(2*a) >= 0 and (-b - math.sqrt(d))/(2*a) <= 2/speed:
            return False
    return True


def evaluate(item, result):
    out = result['outputs']
    expected = item['expected']
    moved = any(any(v) for v in out)
    forwarded = result['forwarded']
    action = ('forward' if forwarded else 'silent' if not out else 'move' if moved else 'zero')
    if any(not math.isfinite(x) for v in out for x in v):
        ok = False
    elif expected == 'forward':
        ok = forwarded == 1 and out == [tuple(item['intent']) + (0.,)*4]
    elif expected == 'silent':
        ok = not out and not forwarded
    elif expected == 'zero':
        ok = bool(out) and not moved and not forwarded
    elif expected == 'escape':
        ok = bool(out) and not forwarded and all(clear_route(v, item['points']) for v in out)
    else:
        raise ValueError(expected)
    stage = item['transfer'] == result['transfer']
    return dict(action=action, motion_ok=ok, stage_ok=stage, passed=ok and stage,
                unsafe_forward=bool(forwarded and expected != 'forward'),
                unnecessary_stop=bool(expected == 'forward' and any(item['intent']) and out and not moved))
