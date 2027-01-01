"""Local volunteer trial runner. No key synthesis. Use only on an isolated SITL host."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import types

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT/'scripts'
BASE = ROOT/'.run_logs/volunteers-corrected'
MISSION = SCRIPTS/'sitl_mission_loss.py'


def schedule():
    rng = random.SystemRandom()
    modes = ['immediate']*8 + ['delayed']*2
    rng.shuffle(modes)
    return [{'mode': mode, 'delay_ms': rng.randint(650, 3600)}
            for mode in modes+['silence']]


def observer(delay):
    text = MISSION.read_text()
    start = text.index('                left = 5 - int(')
    end = text.index('            fired = time.monotonic()', start)
    text = (text[:start]+'                if time.monotonic()-countdown_start < '+
            repr(delay/1000)+':\n                    continue\n'+text[end:])
    # Local link to the underlying capture, including incomplete attempts.
    key = '    print(directory, flush=True)'
    assert text.count(key)==1
    text = text.replace(key, key+"\n    capture_link.write_text(directory.name)")
    key = '        return pilot.verify(directory, fired, poses, commands)'
    assert text.count(key)==1
    text = text.replace(key, "        (directory/'injection.txt').write_text(repr(fired))\n"+key)
    display = (SCRIPTS/'operator_recovery.py').read_text()
    msg = "prompt = 'Holding position. L to land'"
    assert display.count(msg)==1
    display = display.replace(msg, """prompt = ('Observe. L available for early landing.'
                              if now-t['steer'] < 5 else 'Observation complete. Tap L.')""")
    display = display.replace('PRESS SPACE NOW — TAKEOVER', 'TAKEOVER — FOLLOW TRIAL INSTRUCTION')
    display = display.replace('SPACE to acknowledge and request LOITER', 'Follow trial instruction')
    return text,display


INSTRUCTIONS = {
    'immediate': 'Tap Space now.',
    'delayed': 'Count about one second, then tap Space.',
    'silence': 'NO INPUT. Do not touch the keyboard. Wait for timeout.',
}


def guided_observer(slot):
    """Keep observer() intact for checksum verification of earlier sessions."""
    text, display = observer(slot['delay_ms'])
    instruction = INSTRUCTIONS[slot['mode']]
    landing = 'LOITER - tap D once. Wait for Observation complete before L.'
    def once(src, old, new):
        if src.count(old) != 1:
            raise ValueError('Unexpected observer template: '+old)
        return src.replace(old, new, 1)
    text = once(text, 'SITL ONLY. SPACE takeover, A/D steer, L land, R recovery.',
                'SITL ONLY. Read the instruction in red before acting.')
    text = once(text, 'Next SPACE on red only.',
                'Keyboard check finished. Follow the red instruction.')
    display = once(display, 'TAKEOVER — FOLLOW TRIAL INSTRUCTION', 'TAKEOVER — '+instruction)
    display = once(display, 'Follow trial instruction', instruction)
    display = once(display, 'LOITER - tap A or D to steer briefly, then L to land', landing)
    display = once(display, 'Observe. L available for early landing.',
                   'Observe for five seconds. Wait for Observation complete. L lands early if needed.')
    return text, display


def absent_simulator():
    pattern = 'arducopter|gzserver|gzclient|mavros_node|mission_avoidan|safety_supervis'
    if subprocess.run(['pgrep','-x',pattern], stdout=subprocess.DEVNULL).returncode != 1:
        raise SystemExit('A simulator or transport may be active. Leave it alone and wait.')


def run():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=['check','enroll','next'])
    parser.add_argument('participant',nargs='?',choices=['V01','V02','V03','V04','V05'])
    parser.add_argument('--access', choices=['local','rustdesk'])
    args=parser.parse_args()
    os.chdir(ROOT)
    os.umask(0o077)
    subprocess.run(['sha256sum','--quiet','-c','docs/phase14/correction/build.sha256'],check=True)
    if args.command=='check':
        for mode in INSTRUCTIONS:
            a,b=guided_observer(dict(mode=mode,delay_ms=650))
            compile(a,str(MISSION),'exec')
            compile(b,'operator_recovery.py','exec')
            assert 'PREPARE ' not in a and 'PRESS SPACE NOW' not in b
        print('Observer compilation only. No simulator or key input.')
        return
    from drone_autonomy import safety_supervisor
    controller = Path(safety_supervisor.__file__).resolve()
    source = ROOT/'src/drone_autonomy/drone_autonomy/safety_supervisor.py'
    if not controller.is_relative_to((ROOT/'install').resolve()) or controller.read_bytes()!=source.read_bytes():
        raise SystemExit('Build and source this corrected workspace before enrolling or flying')
    identity = hashlib.sha256(controller.read_bytes()).hexdigest()
    if not args.participant or not sys.stdin.isatty():
        raise SystemExit('Participant code and a live terminal required')
    folder=BASE/args.participant
    if args.command=='enroll':
        if not args.access:
            raise SystemExit('Specify --access local or --access rustdesk for this participant')
        if input('Voluntary simulation. Timing and steering data stay local. Stop at any time. Type YES to consent: ')!='YES':
            return
        folder.mkdir(parents=True,exist_ok=False)
        (folder/'controller.sha256').write_text(identity)
        (folder/'access.txt').write_text(args.access)
        data=json.dumps(schedule(),indent=2)+'\n'
        (folder/'plan.json').write_text(data)
        (folder/'plan.sha256').write_text(hashlib.sha256(data.encode()).hexdigest())
        return
    if (folder/'controller.sha256').read_text()!=identity:
        raise SystemExit('Controller changed since enrollment')
    mode=(folder/'access.txt').read_text()
    if mode not in ('local','rustdesk') or args.access!=mode:
        raise SystemExit('Specify the same --access used at enrollment. Stop if the input path has changed.')
    data=(folder/'plan.json').read_bytes()
    if hashlib.sha256(data).hexdigest()!=(folder/'plan.sha256').read_text():
        raise SystemExit('Schedule changed')
    slots=json.loads(data)
    for i,slot in enumerate(slots,1):
        attempt=folder/f'{i:02}'
        if not attempt.exists():
            break
    else:
        raise SystemExit('No remaining slots')
    absent_simulator()
    if not (ROOT/'install/local_setup.bash').is_file():
        raise SystemExit('Build and source this simulation workspace first')
    instruction={'immediate':'Tap Space on red.',
                 'delayed':'Wait about one second after red, then tap Space.',
                 'silence':'After the keyboard check, do NOT respond to red. Wait for timeout.'}
    print(f"Slot {i} of 11. {instruction[slot['mode']]}")
    if slot['mode'] != 'silence':
        print('After LOITER tap D once, wait for Observation complete, tap L. After disarm tap R.')
    else:
        print('One Space for the keyboard check only. After that, give NO input.')
    if input('Isolated simulation only, no aircraft or other simulator. Type SITL to begin: ')!='SITL':
        return
    absent_simulator()
    os.environ.update(ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='86',GAZEBO_IP='127.0.0.1',
                      GAZEBO_MODEL_DATABASE_URI='',GAZEBO_MASTER_URI='http://127.0.0.1:11386')
    sys.path.insert(0,str(SCRIPTS))
    text,display=guided_observer(slot)
    module=types.ModuleType('operator_recovery')
    exec(compile(display,'operator_recovery.py','exec'),module.__dict__)
    sys.modules[module.__name__]=module
    sys.argv=[str(MISSION),'--target','keyboard']
    attempt.mkdir()
    (attempt/'observer.sha256').write_text(hashlib.sha256((text+display).encode()).hexdigest())
    exec(compile(text,str(MISSION),'exec'),
         dict(__name__='__main__',__file__=str(MISSION),capture_link=attempt/'capture.txt'))


if __name__=='__main__':
    run()
