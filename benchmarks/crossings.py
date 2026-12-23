"""Run seeded cases serially against the frozen SITL fixture and its original gates."""
import argparse
import json
import os
from pathlib import Path
import random
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SEED = 71221

def plan():
    rng = random.Random(SEED)
    trials = []
    for i in range(100):
        kind = ('original','mirror','blocked','opposite','corridor')[i%5]
        speed = round(rng.uniform(.9,1.18),5)
        offset = round(rng.uniform(.4,.8),5)
        if kind == 'mirror':
            offset *= -1
        if kind == 'corridor':
            offset = 0.
        walls = {'blocked':[-1.85], 'opposite':[1.85], 'corridor':[-1.85,1.85]}.get(kind,[])
        trials.append(dict(name=f'case{i:03}',kind=kind,speed=speed,offset=offset,walls=walls))
    return trials

def fixture(folder, cases):
    # Private copy preserves the exact code hashed by concurrent city trials.
    import shutil
    for path in ['scripts/retrace','src/drone_autonomy']:
        shutil.copytree(ROOT/path,folder/path)
    shutil.copy2(ROOT/'scripts/run_mission.sh',folder/'scripts')
    for file,indent in [('experiment.py','    '),('check.py','        ')]:
        path = folder/'scripts/retrace'/file
        source = path.read_text()
        assert source.count("'original': (1., .63,")==1
        lines = [f"{c['name']!r}: ({c['speed']}, {c['offset']}, {c['walls']})," for c in cases]
        path.write_text(source.replace("'original': (1., .63,", ('\n'+indent).join(lines)+'\n'+indent+"'original': (1., .63,"))

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('name')
    parser.add_argument('--prepare',action='store_true')
    parser.add_argument('--gust',action='store_true')
    parser.add_argument('--start',type=int,choices=range(100),default=0)
    parser.add_argument('--only',type=int,nargs='+',choices=range(100))
    args = parser.parse_args()
    if args.gust and (args.start or args.only):
        parser.error('Case selection requires seeded crossings')
    if not args.name.isalnum():
        parser.error('Use a fresh alphanumeric name')
    output = ROOT/'.run_logs'/args.name
    cases = plan()
    if args.gust:
        cases=[dict(name=f'gust{i}',kind='original',speed=1.,offset=.63,walls=[],force_n=f)
               for i,f in enumerate((0.,-.5,.5,-1.,1.))]
    output.mkdir()
    (output/'plan.json').write_text(json.dumps(cases,indent=2))
    fixture(output/'fixture',cases)
    if args.gust:
        from gust import instrument
        instrument(output/'fixture/scripts/retrace/experiment.py')
    if args.prepare:
        sys.exit(0)
    subprocess.run(['sha256sum','--quiet','-c','docs/phase7/candidate.sha256'],cwd=ROOT,check=True)
    env = dict(os.environ, PROFILE=str(ROOT),ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='87',
               GAZEBO_MASTER_URI='http://127.0.0.1:11387',GAZEBO_IP='127.0.0.1',
               ROS_LOG_DIR=str(output/'ros'),GAZEBO_MODEL_DATABASE_URI='')
    scripts = output/'fixture/scripts/retrace'
    failures=0
    for c in ([cases[i] for i in args.only] if args.only else cases[args.start:]):
        d=output/c['name']
        with open(d.with_suffix('.log'),'w') as log:
            run=subprocess.run([sys.executable,str(scripts/'experiment.py')],env=dict(env,
                ENCOUNTER=c['name'],GUST_N=str(c.get('force_n',0.)),DRONE_RUN_DIR=str(d)),cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        if run.returncode or not (d/'result.json').exists():
            sys.exit(f'{d.name} incomplete, inspect log before continuing')
        result=subprocess.run([sys.executable,str(scripts/'check.py'),str(d)],capture_output=True,text=True)
        print(result.stdout,result.stderr,flush=True)
        with (output/'verdicts.jsonl').open('a') as f:
            print(json.dumps(dict(**c,passed=result.returncode==0,detail=result.stdout.strip())),file=f)
        if result.returncode:
            failures+=1
            if result.returncode!=1 or 'FAIL' not in result.stdout or failures>=3:
                sys.exit('Review required')
    sys.exit(int(failures>0))
