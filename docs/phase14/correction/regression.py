"""Run the fixed, simulation-only regression set on a clean candidate overlay."""
import datetime, hashlib, json, os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0,str(HERE.parent/'flight'))
import campaign
CASES = ['p456','p456','p456','p441','p198','p067','p095']
SUP = 'src/drone_autonomy/drone_autonomy/safety_supervisor.py'


def now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def check_inputs():
    subprocess.run(['sha256sum','--quiet','-c','docs/phase14/correction/build.sha256'],cwd=ROOT,check=True)
    for line in (HERE.parent/'flight/freeze.sha256').read_text().splitlines():
        digest, path = line.split('  ', 1)
        if path != SUP and hashlib.sha256((ROOT/path).read_bytes()).hexdigest()!=digest:
            raise ValueError(path)
    if campaign.plan()!=json.loads((HERE.parent/'flight/plan.json').read_text()):
        raise ValueError('Frozen plan mismatch')
    return campaign.plan()


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='87':
        raise SystemExit('Source the isolated domain 87 SITL environment first')
    if subprocess.run(['pgrep','-x','gzserver|arducopter|mavros_node|safety_supervis'], stdout=subprocess.DEVNULL).returncode!=1:
        raise SystemExit('Simulator already active')
    from drone_autonomy import safety_supervisor
    installed = Path(safety_supervisor.__file__).resolve()
    if not installed.is_relative_to((ROOT/'install').resolve()) or installed.read_bytes()!=(ROOT/SUP).read_bytes():
        raise SystemExit('Incorrect installed supervisor')
    plan = check_inputs()
    run = ROOT/'.run_logs'/'regression'
    run.mkdir()
    scripts=campaign.generate(run/'fixture',plan)
    checker=hashlib.sha256((scripts/'check.py').read_bytes()).hexdigest()
    if checker!=json.loads((HERE.parent/'flight/results.json').read_text())['checker']:
        raise ValueError('Checker changed')
    env=dict(os.environ,PROFILE=str(ROOT),ROS_LOG_DIR=str(run/'ros'),GAZEBO_IP='127.0.0.1',
             GAZEBO_MASTER_URI='http://127.0.0.1:11387',GAZEBO_MODEL_DATABASE_URI='',OPENBLAS_NUM_THREADS='1')
    for i,key in enumerate(CASES,1):
        path=run/f'{i:02d}'/key
        path.parent.mkdir()
        row=dict(index=i,name=key,started=now(),passed=None)
        with path.with_suffix('.log').open('x') as log:
            p=subprocess.run([sys.executable,str(scripts/'experiment.py')],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,
                             env=dict(env,ENCOUNTER=key,DRONE_RUN_DIR=str(path)))
        row.update(exit_code=p.returncode,finished=now())
        if (path/'result.json').exists():
            result=json.loads((path/'result.json').read_text())
            verdict=subprocess.run([sys.executable,str(scripts/'check.py'),str(path)],cwd=ROOT,env=env,capture_output=True,text=True)
            if verdict.returncode not in (0,1) or not verdict.stdout.startswith(key+(' OK ' if not verdict.returncode else ' FAIL ')):
                raise ValueError(verdict.stderr+verdict.stdout)
            row.update(passed=verdict.returncode==0,gap=result['min_gap'],contacts=result['contacts'],detail=verdict.stdout.strip())
        with (run/'attempts.jsonl').open('a') as fp:
            print(json.dumps(row),file=fp)
        print(i,row.get('detail','incomplete'),flush=True)
        if row['passed'] is not True:
            raise SystemExit('Stopped at first unsuccessful result. Preserve the capture.')


if __name__=='__main__':
    main()
