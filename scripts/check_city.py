"""Require a complete, uninterrupted series of three instrumented SITL runs."""
import json
import sys
from pathlib import Path


def passed(folder):
    record = json.loads((folder / 'summary.json').read_text())
    encounters, = json.loads((folder / 'encounters.json').read_text())
    log = (folder / 'autonomy.log').read_text()
    before, done, _ = log.partition('MISSION COMPLETE')
    return (encounters['unmatched'] == 0 and encounters['beyond_8m'] == 0
            and bool(done) and 'SMART RETRACE' in before
            and (folder / 'end').read_text().startswith('terminal_event ')
            and not any(word in before for word in ('FAULT ', 'RELEASED ', 'ABORTED', 'process has died'))
            and record['waypoints'] == list(range(1, 7))
            and record['landed_disarmed'] and record['terminal_fcu'] == ['LAND', 'False', 'True']
            and record['publishers'] == [['safety_supervisor']]
            and record['peak_z_m'] <= 4.0
            and record['static_origin_gap'][0] >= 1.0
            and len(record['moving_block_origin_gaps_m']) == 4
            and all(g >= 1.0 for g in record['moving_block_origin_gaps_m'])
            and all(record['bumper_frames'].get(f'dyn_block_{i}', 0) > 0 for i in range(4))
            and record['contact_frames'] == 0)


if __name__ == '__main__':
    base = Path(sys.argv[1])
    results = []
    for n in range(1, 4):
        folder = base / f'city{n}'
        try:
            good = passed(folder)
        except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
            print(exc)
            good = False
        results.append(good)
        print(folder, 'PASS' if good else 'FAIL')
    sys.exit(0 if all(results) else 1)
