"""Derive a local close-up of the p456 clearance miss from the archived records."""
import argparse
import csv
import io
import json
import math
from pathlib import Path
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parent


def derive(archive):
    rows = list(csv.reader(io.StringIO(archive.read('p456/motion.csv').decode())))
    commands = csv.DictReader(io.StringIO(archive.read('p456/commands.csv').decode()))
    points = []
    for row in rows:
        t, x, y, z, bx, by, bz = map(float, row)
        gap = math.sqrt(sum(max(abs(a-b) - 1.5, 0)**2 for a,b in zip((x,y,z),(bx,by,bz))))
        points.append((t,gap))
    switches = []
    for r in commands:
        if not switches or switches[-1][1] != r['latest_status']:
            switches.append((float(r['seconds']), r['latest_status']))
    return points,switches


def plot(points, switches):
    low = [(t,g) for t,g in points if g < 1.2]
    tmin, gmin = min(points, key=lambda p:p[1])
    if not low or len(switches)!=5 or switches[3][1]!='VETO separation':
        raise ValueError('Unexpected p456 series')
    # Two fixed scales. Clip only the upper end of the close-up view.
    left, right = 88, 1018
    top, bottom = 129, 357
    x = lambda t:left+(right-left)*(t-6.1)/1.2
    y = lambda g:bottom-(bottom-top)*(g-1.1)/.4
    pad = x(6.15)
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1090 556" role="img" aria-labelledby="t d">',
           '<title id="t">Footpath p456. Origin clearance near the 1.2 metre threshold</title>',
           f'<desc id="d">{len(low)} samples below the gate. Minimum {gmin:.6f} metres at {tmin:.2f} seconds. No contact recorded.</desc>',
           '<rect width="1090" height="556" rx="18" fill="#092235"/>',
           '<g font-family="DejaVu Sans, sans-serif" fill="#f6fbff">',
           '<text x="54" y="52" font-size="23" font-weight="bold">Footpath p456  /  Distance from drone origin to box surface</text>',
           f'<text x="54" y="91" font-size="19" fill="#ffbe78">{len(low)} samples below the gate  ·  {low[0][0]:.2f} to {low[-1][0]:.2f} s  ·  No contact recorded</text>',
           f'<rect x="{left}" y="{y(1.2)}" width="{right-left}" height="{bottom-y(1.2)}" fill="#482f2f"/>']
    for i in range(5):
        g=1.1+i*.1
        stroke='#ffbe78' if i==1 else '#305267'
        svg += [f'<path stroke="{stroke}" stroke-width="2" d="M{left},{y(g):.1f} H{right}"/>',
                f'<text x="19" y="{y(g)+6:.1f}" font-size="17">{g:.1f} m</text>']
    for i in range(7):
        t=6.1+i*.2
        svg.append(f'<text x="{x(t):.1f}" y="393" text-anchor="middle" font-size="18">{t:.1f} s</text>')
    line = ' '.join(f'{x(t):.1f},{y(g):.1f}' for t,g in points if 6.0999<t<7.3001)
    svg += [f'<clipPath id="bounds"><rect x="{left}" y="{top}" width="{right-left}" height="{bottom-top}"/></clipPath>',
            f'<polyline points="{line}" clip-path="url(#bounds)" fill="none" stroke-width="4" stroke="#80eed3"/>']
    for t,g in low:
        svg.append(f'<circle cx="{x(t):.1f}" cy="{y(g):.1f}" r="5" fill="#ffbe78"/>')
    svg += [f'<path d="M{x(tmin):.1f},{y(gmin)-7:.1f} v-73 h110" stroke="white" fill="none"/>',
            f'<text x="{x(tmin)+12:.1f}" y="{y(gmin)-92:.1f}" font-size="21" font-weight="bold">{gmin:.3f} m at {tmin:.2f} s</text>',
            f'<rect x="{pad:.1f}" y="419" width="{right-pad:.1f}" height="43" fill="#175459" rx="6"/>',
            f'<text x="{pad+15}" y="447" font-size="18">Latest status  /  VETO separation from {switches[3][0]:.2f} s through this view</text>',
            '<text x="88" y="507" fill="#bfd2de" font-size="17">Fixture time. The status is asynchronous. It cannot establish which command caused the miss.</text>',
            '</g></svg>']
    return '\n'.join(svg)+'\n',tmin,gmin,len(low)


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--check',action='store_true')
    args=parser.parse_args()
    with ZipFile(ROOT/'flight/traces.zip') as a:
        points, changes=derive(a)
    graphic,t,gap,n=plot(points, changes)
    item, = [r for r in json.loads((ROOT/'flight/results.json').read_text())['attempts']
             if r['name']=='p456' and r['passed'] is not None]
    if item['passed'] or item['contacts']!=0 or abs(item['gap']-gap)>1e-8 or n!=7 or round(t,2)!=6.72:
        raise ValueError('Clearance story disagrees with trace or verdict')
    path=ROOT/'p456.svg'
    if args.check:
        if graphic!=path.read_text():
            raise ValueError('Stale p456 figure')
    else:
        path.write_text(graphic)
    print('p456', n,'samples under gate, minimum',round(gap,6))
