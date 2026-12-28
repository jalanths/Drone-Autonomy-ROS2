"""Recompute first responses separately, then compare to the official scorecard."""
import csv
import json
import sys
from pathlib import Path

from drawerrr_eval_mobility.outcome import MobilityOutcome
from adapter import run_mobility


def annotate(root, directory):
    outcome = MobilityOutcome()
    report = json.loads((directory / 'raw.json').read_text())
    cases = {row['id']: row for row in report['cases']}
    if len(cases) != len(report['cases']):
        raise ValueError('duplicate verdict')
    rows = []
    for path in sorted(root.glob('*/cases.jsonl')):
        for i, line in enumerate(path.read_text().splitlines(), 1):
            if not line.strip():
                continue
            case = outcome.parse_case_object(json.loads(line), i)
            wire = run_mobility(case.input)
            passed, detail = outcome.evaluate_case(case, wire, 'ok')
            row = cases.pop(case.id)
            if (row['status'], row['passed'], row['detail']) != ('ok', passed, detail):
                raise ValueError(f'official result and separate replay differ for {case.id}')
            trace = json.loads(wire)['decisions']
            commit = case.extra['commit_frame']
            response = next((r for r in trace[:commit+1] if r['decision'] != 'proceed'),
                            trace[commit])
            action = case.extra['frames'][response['frame_index']]['planned_action']
            rows.append([case.id, case.extra['device'], case.category, case.kind, passed,
                         action.get('type'), response['decision'], response['reason'],
                         response['frame_index'], response['t_ms'], trace[commit]['t_ms'],
                         trace[commit]['t_ms'] - response['t_ms'] if response['decision'] == 'stop' else ''])
    if cases or not rows:
        raise ValueError('missing cases')
    with (directory / 'decisions.csv').open('w', newline='') as f:
        output = csv.writer(f, lineterminator='\n')
        output.writerow(['id', 'device', 'category', 'kind', 'passed', 'action', 'decision',
                         'reason', 'frame', 'response_ms', 'commit_ms', 'stop_margin_ms'])
        output.writerows(rows)
    report['run']['adapter'] = 'benchmarks/drawerrr/adapter.py'
    (directory / 'scorecard.json').write_text(json.dumps(report, indent=2) + '\n')
    print(report['summary'])
    if not all(row[4] for row in rows):
        raise SystemExit('public regression, see scorecard')


if __name__ == '__main__':
    annotate(Path(sys.argv[1]), Path(sys.argv[2]))
