#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
python3 -c 'import sys; assert sys.version_info >= (3,10), "Python 3.10+ required"'
python3 -B docs/phase14/correction/history.py manifest
python3 docs/phase6/verify.py
python3 benchmarks/report.py --check
python3 benchmarks/audit.py
python3 benchmarks/verify_handover.py
python3 benchmarks/review_data.py
