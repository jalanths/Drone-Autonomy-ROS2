"""Offline replay and audit. Produce a machine-readable receipt, including failures."""
import datetime
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
if len(sys.argv) != 2 or not __debug__:
    raise SystemExit('Use Python 3.10 without -O and supply a new output filename')
receipt = Path(sys.argv[1]).resolve()
checks = [
    ('manifest', ['sha256sum', '--quiet', '-c', 'docs/phase14/reproduction/inputs.sha256']),
    ('archive evidence', ['bash', 'verify.sh']),
    ('interventions', ['python3', '-B', 'benchmarks/check_release.py']),
    ('historical dashboard', ['node', 'benchmarks/dashboard_test.js']),
    ('explorer scripts', ['node', 'benchmarks/check_explorer.js']),
    ('original 100', ['python3', '-B', 'docs/phase12/replay.py']),
    ('earlier 50', ['python3', '-B', 'docs/phase14/correction/history.py', 'fifty']),
    ('earlier 10000', ['python3', '-B', 'docs/phase14/correction/history.py', 'ten-thousand']),
    ('earlier analysis', ['python3', '-B', 'docs/phase13/analysis/build.py', '--check']),
    ('50000 callbacks', ['python3', '-B', 'docs/phase14/correction/history.py', 'fifty-thousand']),
    ('500 planned crossings', ['python3', '-B', 'docs/phase14/correction/history.py', 'five-hundred']),
    ('outcome accounting', ['python3', '-B', 'docs/phase14/report.py', '--check']),
    ('corrected regression', ['python3', '-B', 'docs/phase14/correction/replay.py']),
    ('additional simulation checks', ['python3', '-B', 'docs/phase14/followup/audit.py']),
    ('operator prompt compilation', ['python3', '-B', 'docs/phase14/operators/trial.py', 'check']),
    ('operator scoring fixtures', ['python3', '-B', 'docs/phase14/operators/selfcheck.py']),
    ('clearance figure', ['python3', '-B', 'docs/phase14/clearance.py', '--check']),
]
report = dict(kind='simulation evidence audit', utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
              platform=platform.system(), machine=platform.machine(), python=platform.python_version(),
              manifest=hashlib.sha256((HERE/'inputs.sha256').read_bytes()).hexdigest(), steps=[], passed=False)
with receipt.open('x', encoding='utf-8') as out, tempfile.TemporaryDirectory() as tmp:
    env = dict(HOME=tmp, TMPDIR=tmp, LANG='C.UTF-8', PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1',
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', PATH=str(Path(sys.executable).parent)+':'+os.environ['PATH'])
    try:
        for name, cmd in checks:
            result = subprocess.run(cmd, cwd=ROOT, env=env, text=True, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, timeout=600)
            print(name, 'OK' if not result.returncode else 'FAILED', flush=True)
            step = dict(check=name, exit_code=result.returncode,
                        output_sha256=hashlib.sha256(result.stdout.encode()).hexdigest())
            report['steps'].append(step)
            if result.returncode:
                print(result.stdout[-1600:], file=sys.stderr)
                raise SystemExit(result.returncode)
        report['passed'] = True
    finally:
        json.dump(report, out, indent=2)
        out.write('\n')
print('Receipt written. A successful audit means the evidence reproduced, even if a case failed.')
