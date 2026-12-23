"""Summarise full city evidence independently of the mission log."""
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np


def static_gap(world, xyz):
    """Point to collision primitive, excluding the landing plane."""
    nearest = (float('inf'), '')
    for model in ET.parse(world).findall('world/model'):
        name = model.get('name')
        if name.startswith('dyn_block_') or name in ('ground_plane', 'iris_demo'):
            continue
        pose = np.fromstring(model.findtext('pose'), sep=' ')
        assert not any(pose[3:5])
        c, s = math.cos(pose[5]), math.sin(pose[5])
        local = (xyz-pose[:3]) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        for collision in model.findall('link/collision'):
            offset = np.fromstring(collision.findtext('pose', '0 0 0 0 0 0'), sep=' ')
            assert not any(offset[3:])
            d = local-offset[:3]
            shape = collision.find('geometry')[0]
            if shape.tag == 'box':
                half = np.fromstring(shape.findtext('size'), sep=' ')/2
                gap = np.linalg.norm(np.maximum(abs(d)-half, 0.), axis=1)
            elif shape.tag == 'sphere':
                gap = np.maximum(0., np.linalg.norm(d, axis=1)-float(shape.findtext('radius')))
            else:
                assert shape.tag == 'cylinder'
                radial = np.linalg.norm(d[:, :2], axis=1)-float(shape.findtext('radius'))
                vertical = abs(d[:, 2])-float(shape.findtext('length'))/2
                gap = np.hypot(np.maximum(0., radial), np.maximum(0., vertical))
            nearest = min(nearest, (float(gap.min()), name))
    return nearest


def summary(folder):
    events = Counter()
    frames = Counter()
    contacts = []
    fcu, publishers, status, phase = [], set(), '', ''
    last, transitions = '', Counter()
    altitude = []
    with (folder/'events.csv').open() as file:
        for row in list_header(csv.reader(file)):
            ns, wall, event, *v = row
            events[event] += 1
            if event == 'fcu':
                fcu = v
            elif event == 'bumper':
                frames[v[0]] += 1
                if v[1]:
                    contacts.append(float(ns)*1e-9)
            elif event == 'phase':
                phase = v[0]
            elif event == 'status':
                status = v[0]
                if status != last:
                    transitions[status] += 1
                last = status
            elif event == 'publishers' and phase in ('MISSION', 'RETRACE'):
                publishers.add(tuple(v))
            elif event == 'pose':
                altitude.append(float(v[2]))
    positions = np.loadtxt(folder/'positions.csv', delimiter=',')
    summary = json.loads((folder/'comparison.json').read_text())[0]
    summary.update(static_origin_gap=static_gap(folder.parent/'city.world', positions[:, 1:4]),
                   events=events, bumper_frames=frames, contact_frames=len(contacts),
                   contact_bursts=sum(b-a > .2 for a, b in zip(contacts, contacts[1:]))+bool(contacts),
                   terminal_fcu=fcu, publishers=sorted(publishers), peak_local_z=max(altitude, default=None),
                   status_transitions=transitions,
                   landed_disarmed=bool(summary['controller_complete'] and len(summary['waypoints']) == 6
                                        and fcu == ['LAND', 'False', 'True']
                                        and abs(positions[-1, 3]-positions[0, 3]) < .25))
    return summary


def list_header(reader):
    next(reader)
    yield from reader


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        print(json.dumps(summary(Path(arg)), indent=2))
