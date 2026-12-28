"""Check the offline review against its inputs without network, ROS or writes."""
import csv
import hashlib
from html.parser import HTMLParser
import io
from pathlib import Path
import re
from urllib.parse import urlsplit
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "docs"


def require(valid, description):
    if not valid:
        raise ValueError(description)


def rows(name):
    with (DOC / name).open(encoding="utf8", newline="") as stream:
        return list(csv.DictReader(stream))


class Page(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = set()
        self.refs = set()

    def handle_starttag(self, tag, attrs):
        for key, value in attrs:
            if key == "id":
                require(value not in self.ids, f"Duplicate ID {value}")
                self.ids.add(value)
            if key in ("src", "href", "poster"):
                self.refs.add(value)


def check_links():
    page = Page()
    page.feed((DOC / 'index.html').read_text())
    for link in page.refs:
        target = urlsplit(link)
        if target.scheme:
            continue
        if target.path:
            require((DOC / target.path).is_file(), link)
        else:
            require(target.fragment in page.ids, link)
    intro = (ROOT / 'README.md').read_text()
    require('**JALANTH S · Individual entry · PES UNIVERSITY College**' in intro, 'credit')
    for anchor in ('explore', 'handover', 'phase12'):
        require(anchor in page.ids and
                f'https://jalanths.github.io/Drone-Autonomy-ROS2/#{anchor}' in intro, anchor)
    for path in [ROOT/'README.md', *sorted((DOC/'phase13').glob('*.md'))]:
        for link in re.findall(r'\]\(([^)\s]+)\)', path.read_text()):
            target = urlsplit(link)
            if not target.scheme and target.path:
                require((path.parent / target.path).exists(), f'{path.name} → {link}')
    print('README credit, live targets, review links and local homepage assets OK')


def check_evidence():
    public = rows("phase12/decisions.csv")
    require(len(public) == len({r['id'] for r in public}) == 48, 'public cases')
    require(all(r['passed'] == 'True' for r in public), 'public failures')
    safe = [r for r in public if r['kind'] == 'safe']
    require(len(safe) == 11 and all(r['decision'] == 'proceed' for r in safe), 'safe set')
    require(len([r for r in public if r['device'] == 'drone']) == 6 and
            all(r['device'] != 'drone' for r in safe), 'drone set')
    trials = rows('phase7/handover/trials.csv')
    require(len(trials) == 11 and all(0 < float(r['request_to_manual_s']) <= 5 for r in trials),
            'operator transfer')
    require([r['session.trial'] for r in trials if r['outcome'] != 'Pass'] == ['1.2'], 'recovery')
    stats = rows('phase10/observations.csv')
    require(len(stats) == len({r['case'] for r in stats}) == 100, 'crossings')
    totals = [0, 0, 0, 0]
    with ZipFile(DOC/'phase7/trajectories.zip') as archive:
        for r in stats:
            with archive.open(r['case'] + '/commands.csv') as f:
                samples = list(csv.DictReader(io.TextIOWrapper(f)))
            veto = [s['latest_status'].startswith('VETO ') for s in samples]
            seq = sum(v and not prev for prev,v in zip([False]+veto, veto))
            zeros = sum(v and all(float(s['enu_'+a]) == 0 for a in 'xyz')
                        for v,s in zip(veto, samples))
            counts = [len(samples), sum(veto), seq, zeros]
            require(counts[:3] == [int(r[k]) for k in ('outputs','veto_labels','veto_sequences')],
                    r['case'])
            totals = [a + b for a,b in zip(totals,counts)]
    require(totals == [32000, 18396, 198, 585], f'intervention totals {totals}')
    print('Public case composition, handover and archived veto counts OK')
    for row in (DOC/'phase13/docker-inputs.sha256').read_text().splitlines():
        expected, filename = row.split('  ', 1)
        require(hashlib.sha256((ROOT/filename).read_bytes()).hexdigest() == expected, filename)
    print('Dockerfile, ignore list and replay input digests OK')


if __name__ == "__main__":
    check_links()
    check_evidence()
