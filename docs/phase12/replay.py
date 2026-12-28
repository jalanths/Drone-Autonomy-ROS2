"""Run only the frozen, recorded crossing checker, then require all archived verdicts."""
from pathlib import Path
import json
import subprocess
import sys

root = Path(__file__).resolve().parents[2]
subprocess.run([sys.executable, "-B", "benchmarks/replay_crossings.py"],
               cwd=root, check=True)
records = json.loads((root / "docs/phase7/validation-crossings.json").read_text())["records"]
count = sum(record["passed"] is True for record in records)
if count != 100 or len(records) != 100:
    raise SystemExit(f"Unexpected recorded verdicts: {count}/{len(records)}")
print(f"Recorded simulator replay: {count}/{len(records)} passed. No new flights.")
