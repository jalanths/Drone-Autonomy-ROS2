"""Temporary parser fixtures only. No ROS, keyboard or participant evidence."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from trial import schedule
from report import assess

if not __debug__:
    raise SystemExit('Use normal Python')
s=schedule()
assert len(s)==11 and [r['mode'] for r in s].count('delayed')==2
assert all(650<=r['delay_ms']<=3600 for r in s)
with TemporaryDirectory() as temp:
    d=Path(temp)
    (d/'injection.txt').write_text('10')
    (d/'outputs.csv').write_text('10.2,0,0,0,0,0\n15.4,0,0,0,0,0\n')
    def fixture(times,mode):
        data=dict(case='keyboard',passed=True,reaction_s=.5,seconds=times,response_mps=.4)
        (d/'recovery.json').write_text(json.dumps(data))
        return assess(dict(mode=mode),d)
    t=dict(TAKEOVER_REQUESTED=.2,display=.21,ack_sent=.71,MANUAL=1.,FCU_LOITER=1.,steer=1.2,land=6.3)
    assert fixture(t,'immediate')['full']
    assert not fixture(dict(t,land=3.),'delayed')['full']
    assert not fixture(dict(t,MANUAL=5.21),'immediate')['transfer']
    silent=dict(TAKEOVER_REQUESTED=.2,display=.21,FAILSAFE=5.2)
    assert fixture(silent,'silence')['silence_gate']
    (d/'outputs.csv').write_text('10.2,0,0,0,0,0\n15.4,0,0,1,0,0\n')
    assert not fixture(silent,'silence')['silence_gate']
print('Temporary parser and schedule fixtures only. No human trials.')
