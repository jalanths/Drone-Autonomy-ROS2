"""Inspect the same horizontal plane crossing at a fixed instant in four simulations."""
from csv import reader
from math import sqrt
from pathlib import Path
from zipfile import ZipFile

HERE=Path(__file__).resolve().parent


def inspect(bundle, name):
    with ZipFile(bundle) as archive:
        rows = [list(map(float, row)) for row in reader(archive.read(name+'/motion.csv').decode().splitlines())]
    def distance(s):
        return sqrt(sum(max(abs(s[j]-s[j+3])-1.5,0)**2 for j in range(1,4)))
    closest = min(rows,key=distance)
    sample = min(rows,key=lambda s:abs(s[0]-4.8))
    if abs(sample[0]-4.8)>.021:
        raise ValueError('Missing comparison sample')
    # Positive lateral clearance on the negative-X side of the 3 m crossing cube.
    return (sample[4]-1.5-sample[1],closest[0],distance(closest))


if __name__=='__main__':
    print('Build,side clearance near 4.8s (m),time of minimum (s),minimum 3D gap (m)')
    for label, archive, name in [('Original',HERE.parent/'flight/traces.zip','p456')]+[
            ('Corrected '+str(i),HERE/'traces.zip',f'{i:02}/p456') for i in range(1,4)]:
        print(label, *(f'{x:.3f}' for x in inspect(archive,name)), sep=',')
