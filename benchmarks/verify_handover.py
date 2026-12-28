"""Verify the December 28 keyboard supplement offline, including the failed trial."""
import csv
from hashlib import sha256
import json
from math import isclose, isfinite
from pathlib import Path
from statistics import median
from zipfile import ZipFile

BASE = Path(__file__).resolve().parents[1] / 'docs/phase7'
DIR = BASE / 'handover'


def check(ok, message):
    if not ok:
        raise ValueError(message)


def audit_trial(z, row, summary):
    key = f"{row['session']}.{row['trial']}"

    def read(name):
        data = z.read(f'{key}/{name}')
        check(sha256(data).hexdigest() == row['files'][name], f'{key} {name} changed')
        return data

    def numbers(name):
        rows = [list(map(float, line)) for line in csv.reader(read(name).decode().splitlines())]
        check(rows and all(len(x) == 6 and all(map(isfinite, x)) for x in rows), key)
        check(all(a[0] <= b[0] for a, b in zip(rows, rows[1:])), f'{key} time order')
        return rows

    result = json.loads(read('recovery.json'))
    check(result == row['result'] and result['case'] == 'keyboard', key)
    t = result['seconds']
    states = json.loads(read('fcu.json'))
    outputs = numbers('outputs.csv')
    motion = numbers('motion.csv')
    loiter = next(ts for ts, mode, connected, armed in states
                  if mode == 'LOITER' and connected and armed)
    # Normalize observer monotonic times to the recorded injection event.
    start = loiter - t['FCU_LOITER']
    check(0 < t['TAKEOVER_REQUESTED'] <= t['display'] < t['ack_sent']
          <= t['TAKEOVER_ACKNOWLEDGED'] <= t['mode_sent']
          < min(t['MANUAL'], t['FCU_LOITER'])
          <= max(t['MANUAL'], t['FCU_LOITER']) < t['steer']
          < t['land'] <= t['FAILSAFE'] < t['disarm'] < t['resume']
          <= t['RECOVERY_RESTART_REQUIRED'], f'{key} event sequence')
    after = [x for x in outputs if x[0] >= loiter]
    late = sum(x[0] > start + t['MANUAL'] + .1 for x in outputs)
    zero = next(x[0] for x in outputs if x[0] >= start and not any(x[2:]))
    check(0 <= zero-start < .6 and not any(any(x[2:]) for x in outputs if x[0] >= zero),
          f'{key} stop response')
    response = max(x[-1] for x in motion if .2 < x[0]-start-t['steer'] < 2.5)
    check(response > .15 and isclose(response, result['response_mps']), f'{key} steering')
    check(any(t['land'] <= ts-start < t['disarm'] and mode == 'LAND' and armed
              for ts, mode, connected, armed in states)
          and states[-1][1:] == ['LAND', True, False]
          and motion[-1][4] == result['final_z'] and abs(motion[-1][4]) < .25
          and motion[-1][-1] < .1, f'{key} landing')
    transfer = t['MANUAL'] - t['TAKEOVER_REQUESTED']
    steer = t['land'] - t['steer']
    post = motion[-1][0] - start - t['RECOVERY_RESTART_REQUIRED']
    delta = (t['FCU_LOITER'] - t['MANUAL']) * 1000
    reaction = t['ack_sent'] - t['display']
    check(transfer < 5 and steer >= 5 and row['prompt_complete'], f'{key} timing')
    check(result['passed'] == (post > 1.5) and result['late_commands'] == late == 0
          and isclose(result['reaction_s'], reaction), f'{key} recorded verdict')
    check(row['commands_after_loiter'] == len(after)
          and row['nonzero_after_loiter'] == sum(any(x[2:]) for x in after) == 0
          and row['after_manual_100ms'] == late, f'{key} outputs')
    for field, value in [('request_to_manual_s', transfer), ('steering_s', steer),
                         ('post_recovery_s', post), ('loiter_minus_manual_ms', delta)]:
        check(isclose(row[field], value, abs_tol=1e-9), f'{key} {field}')
    expected = [reaction, transfer, steer, post, delta, len(after), 0, late]
    check(summary[:2] == [key, 'Pass' if result['passed'] else 'Fail']
          and len(summary) == len(expected)+2
          and all(isclose(float(v), e, abs_tol=1e-9) for v, e in zip(summary[2:], expected)),
          f'{key} CSV summary')


def main():
    report = json.loads((DIR/'results.json').read_text())
    check(report['manifest'] == sha256((BASE/'candidate.sha256').read_bytes()).hexdigest(),
          'Different controller manifest')
    rows = report['attempts']
    check([(r['session'], r['trial']) for r in rows] ==
          [(1, 1), (1, 2)] + [(2, i) for i in range(1, 10)], 'Session coverage')
    with (DIR/'trials.csv').open() as f:
        summaries = list(csv.reader(f))[1:]
    check(len(rows) == len(summaries), 'CSV coverage')
    with ZipFile(DIR/'telemetry.zip') as z:
        check(len(z.namelist()) == len(set(z.namelist())) == 44, 'Telemetry files')
        for row, summary in zip(rows, summaries):
            audit_trial(z, row, summary)
    good = [r for r in rows if r['result']['passed']]
    check(len(good) == 10 and not rows[1]['result']['passed'], 'Recovery failure')
    check([i for i,r in enumerate(rows) if r['loiter_minus_manual_ms'] > 0] == [5],
          'Observer ordering flag')
    check([i for i,r in enumerate(rows) if r['commands_after_loiter']] == [1, 7],
          'Zero output observations')
    times = [r['request_to_manual_s'] for r in good]
    print(f'Final handover verified. 11 transfers, 10 complete passes. Trial 1.2 failed recovery observation. Median {median(times):.3f} s, max {max(times):.3f} s among passes.')


if __name__ == '__main__':
    main()
