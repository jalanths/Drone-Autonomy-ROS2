"""Re-exercise the original 50,000 fixtures against this pinned build in a private copy."""
import gzip
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SOURCE = 'src/drone_autonomy/drone_autonomy/safety_supervisor.py'
CHECKS = Path('docs/phase14/checks')


def main(out):
    out = out.resolve()
    subprocess.run(['sha256sum','--quiet','-c','docs/phase14/correction/build.sha256'],cwd=ROOT,check=True)
    with tempfile.TemporaryDirectory() as temp:
        work = Path(temp)
        for name in ['src/drone_autonomy', 'docs/phase13/randomized', str(CHECKS)]:
            shutil.copytree(ROOT/name,work/name)
        folder = work/CHECKS
        freeze = folder/'freeze.sha256'
        lines = []
        for line in freeze.read_text().splitlines():
            digest, name = line.split('  ', 1)
            if name==SOURCE:
                digest = hashlib.sha256((work/name).read_bytes()).hexdigest()
            elif not (work/name).exists():
                (work/name).parent.mkdir(parents=True,exist_ok=True)
                shutil.copy2(ROOT/name,work/name)
            lines.append(digest+'  '+name)
        freeze.write_text('\n'.join(lines)+'\n')
        subprocess.run([sys.executable,'-B',str(folder/'trials.py'),str(out)],cwd=work,check=True)
        shutil.copy2(freeze,out/'candidate-inputs.sha256')
        with gzip.open(ROOT/CHECKS/'records.csv.gz','rb') as old:
            if old.read()!=(out/'records.csv').read_bytes():
                raise ValueError('Decisions differ from historical callback records. Inspect both.')
        print('50,000 callback record rows byte-identical to the original uncompressed CSV.')


if __name__=='__main__':
    main(Path(sys.argv[1]))
