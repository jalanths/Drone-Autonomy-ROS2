"""Local-only simulation runner. No controller changes. See Protocol.md."""
import argparse,datetime,hashlib,json,os,random,shutil,subprocess,sys,time
from pathlib import Path
base=Path(__file__).resolve().parent
root=base.parents[2]
sys.path.insert(0,str(root/'benchmarks'))
from crossings import fixture
def plan():
    rng=random.Random(14261229)
    scenarios=['footpath','courtyard','delivery']
    cases=[]
    for i in range(500):
        kind=scenarios[i%3]
        sign=1 if (i//3)%2==0 else -1
        width=round(rng.uniform(1.95,2.65),5)
        offset=round(sign*rng.uniform(.38,.85),5)
        walls=[]
        if kind=='courtyard':
            walls=[-width,width]
            offset=round(sign*rng.uniform(.0,.15),5)
        if kind=='delivery':
            walls=[-sign*width]
        cases.append(dict(name=f'p{i:03}',kind=kind,offset=offset,walls=walls,
            speed=round(rng.uniform(.94,1.15),5),delay=round(rng.uniform(.05,.55),5),
            start=round(rng.uniform(1.4,4.1),5),pause=round(rng.uniform(.03,.52),5)))
    return cases
def generate(folder,rows):
    fixture(folder,rows)
    scripts=folder/'scripts/retrace'
    # Advance the recorded path through a delayed departure and a mid-path pause.
    for script in ('experiment.py','check.py'):
        file=scripts/script
        src=file.read_text()
        key='scenario' if script=='experiment.py' else "result['scenario']"
        anchor='trace = np.loadtxt' if script=='experiment.py' else 'ref = np.loadtxt'
        indent='' if script=='experiment.py' else '    '
        idx=src.index(indent+anchor)
        end=src.index('\n',idx)
        code=(f"c=json.loads(Path(__file__).with_name('schedule.json').read_text())[str({key})]\n"
              "def schedule(t):\n"
              "    u=np.maximum(0.,t-c['delay'])\n"
              "    return (u-np.clip(u-c['start'],0.,c['pause']))*c['speed']")
        src=src[:end]+'\n'+indent+code.replace('\n','\n'+indent)+src[end:]
        src=src.replace('np.interp(t*speed,','np.interp(schedule(t),')
        if script=='experiment.py':
            src=src.replace("scenario = os.environ.get('ENCOUNTER', 'original')","")
            src=src.replace('trace = np.loadtxt',"scenario = os.environ['ENCOUNTER']\ntrace = np.loadtxt",1)
            src=src.replace("    world.write(out/'test.world')","    from scenery import decorate\n    decorate(w,c)\n    world.write(out/'test.world')")
        file.write_text(src)
    (scripts/'schedule.json').write_text(json.dumps({c['name']:c for c in rows}))
    shutil.copyfile(base/'scenery.py',scripts/'scenery.py')
    return scripts
def verify():
    for line in (base/'freeze.sha256').read_text().splitlines():
        sha,path=line.split('  ',1)
        if hashlib.sha256((root/path).read_bytes()).hexdigest()!=sha:raise ValueError(path)
    subprocess.run(['sha256sum','--quiet','-c','docs/phase7/candidate.sha256'],cwd=root,check=True)
    rows=json.loads((base/'plan.json').read_text())
    if rows!=plan():raise ValueError('plan mismatch')
    return rows
def now():return datetime.datetime.now(datetime.timezone.utc).isoformat()
def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('name')
    parser.add_argument('--start',type=int,default=0,choices=range(500))
    args=parser.parse_args()
    if not args.name.isalnum():raise ValueError('use a new alphanumeric run ID')
    rows=verify()
    run=root/'.run_logs'/args.name
    run.mkdir()
    scripts=generate(run/'fixture',rows)
    env=dict(os.environ,PROFILE=str(root),ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='87',
        GAZEBO_MASTER_URI='http://127.0.0.1:11387',GAZEBO_IP='127.0.0.1',ROS_LOG_DIR=str(run/'ros'),
        GAZEBO_MODEL_DATABASE_URI='',OPENBLAS_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
    for case in rows[args.start:]:
        name=case['name']
        d=run/name
        for attempt in (1,2):
            if attempt==2:
                d=run/'retry'/name
                d.parent.mkdir(exist_ok=True)
            entry=dict(**case,attempt=attempt,started=now())
            with d.with_suffix('.log').open('x') as log:
                proc=subprocess.run([sys.executable,str(scripts/'experiment.py')],env=dict(env,
                    ENCOUNTER=name,DRONE_RUN_DIR=str(d)),cwd=root,stdout=log,stderr=subprocess.STDOUT)
            if (d/'result.json').exists():
                res=subprocess.run([sys.executable,str(scripts/'check.py'),str(d)],cwd=root,env=env,text=True,capture_output=True)
                if res.returncode not in (0,1) or not res.stdout.startswith((name+' OK ',name+' FAIL ')):
                    raise RuntimeError(res.stderr+res.stdout)
                result=json.loads((d/'result.json').read_text())
                entry.update(passed=res.returncode==0,detail=res.stdout.strip(),gap=result['min_gap'],contacts=result['contacts'])
            else:
                entry.update(passed=None,detail='incomplete')
            entry.update(finished=now(),exit_code=proc.returncode)
            with (run/'attempts.jsonl').open('a') as f:print(json.dumps(entry),file=f)
            print(name,attempt,entry['detail'],flush=True)
            if entry['passed'] is not None:break
            if attempt==1:time.sleep(8)
if __name__=='__main__':main()
