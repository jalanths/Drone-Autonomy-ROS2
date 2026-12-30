"""Reconstruct the parent controller in a disposable tree to audit its frozen records."""
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SOURCE = 'src/drone_autonomy/drone_autonomy/safety_supervisor.py'
SCRIPTS = {
    'fifty': 'docs/phase13/flight/replay.py',
    'ten-thousand': 'docs/phase13/randomized/audit.py',
    'fifty-thousand': 'docs/phase14/checks/audit.py',
    'five-hundred': 'docs/phase14/flight/replay.py',
}


def reconstruct(destination):
    subprocess.run(['sha256sum','--quiet','-c',str(HERE/'build.sha256')],cwd=ROOT,check=True)
    for folder in ('src','scripts','benchmarks','docs'):
        shutil.copytree(ROOT/folder,destination/folder,ignore=shutil.ignore_patterns('__pycache__','.run_logs'))
    subprocess.run(['patch','--batch','--fuzz=0','-R','-p1','-i',str(HERE/'open-corner.patch')],
                   cwd=destination,check=True)
    actual=hashlib.sha256((destination/SOURCE).read_bytes()).hexdigest()
    if actual!='99f6e6759b9441117b79af3d9ae0ed6fa6538cbf3ad8972b44d185660bafac3e':
        raise ValueError('Parent identity mismatch')
    subprocess.run(['sha256sum','--quiet','-c','docs/phase7/candidate.sha256'],cwd=destination,check=True)


if __name__=='__main__':
    if len(sys.argv)!=2 or sys.argv[1] not in ('all','manifest',*SCRIPTS):
        raise SystemExit('Choose all, manifest or one named historical audit')
    mode=sys.argv[1]
    with tempfile.TemporaryDirectory() as tmp:
        destination=Path(tmp)
        reconstruct(destination)
        for key, script in SCRIPTS.items():
            if mode in ('all',key):
                subprocess.run([sys.executable,'-B',script],cwd=destination,check=True)
