#!/usr/bin/env bash
# Bound the CPU exercise to the fixture and a single competing computation.
set -eo pipefail
export OPENBLAS_NUM_THREADS=1
out=${1:?new test id}
core=$(python3 -c 'import os; print(max(os.sched_getaffinity(0)))')
taskset -c "$core" python3 -c 'import time
stop=time.monotonic()+180
while time.monotonic()<stop:
    sum(range(20000))' &
worker=$!
trap 'kill -TERM "$worker" 2>/dev/null || true; wait "$worker" || true' EXIT
taskset -c "$core" bash benchmarks/transport.sh "$out"
kill -0 "$worker"
echo "30 DDS probes completed with one other calculation sharing the CPU."
