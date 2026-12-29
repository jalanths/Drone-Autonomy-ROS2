"""Check repository-to-archive parity. Only run in a full Git checkout."""
import hashlib
from pathlib import Path
import subprocess
import zipfile

root = Path(__file__).resolve().parents[3]
name = 'Drawerrr-2026'
archive = root / (name + '.zip')
expected = (root / (name + '.zip.sha256')).read_text().split()
actual = hashlib.sha256(archive.read_bytes()).hexdigest()
if expected != [actual, archive.name]:
    raise SystemExit('Archive checksum mismatch')
files = subprocess.check_output(
    ['git', 'ls-files', '-z', '--', '.github/workflows/recorded-evidence.yml', '.dockerignore',
     '.gitignore', 'Dockerfile', 'README.md', 'benchmarks', 'docs', 'scripts', 'src', 'verify.sh'],
    cwd=root).decode().strip('\0').split('\0')
with zipfile.ZipFile(archive) as bundle:
    members = [n for n in bundle.namelist() if not n.endswith('/')]
    if sorted(members) != sorted(name + '/' + f for f in files):
        raise SystemExit('Unexpected, duplicated or missing archive path')
    for filename in files:
        data = (root / filename).read_bytes()
        if filename == 'README.md':
            data = b''.join(s for s in data.splitlines(True) if b'](Drawerrr-2026.zip)' not in s)
        if data != bundle.read(name + '/' + filename):
            raise SystemExit('Content mismatch in ' + filename)
print('ZIP matches', len(files), 'tracked source and evidence files', actual)
