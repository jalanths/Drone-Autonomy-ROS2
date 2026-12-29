# Can the supervisor distinguish a safe command from an unsafe one?

[**Compare policies and fresh flights**](analysis/index.html) · [Statistical interpretation](analysis/README.md) · [Flight protocol and results](flight/README.md)

[Offline explorer](../index.html#phase13) · [Full protocol and randomized results](randomized/README.md) · [False interventions and authorization](Interventions.md) · [Docker evidence](Docker.md)

The controller and settings are unchanged from the published Phase 12 revision `7f9806e`. The earlier flight records remain intact. Keep the denominators separate.

| Evidence | Observed outcome | Scope |
|---|---|---|
| [Fresh crossings](flight/results.csv) | 50/50 passed, zero contacts, no retries, minimum origin gap 1.851 m in case023 | Ten per known geometry family, frozen locally before the run. No rotor allowance. |
| [Supplementary probes](analysis/probes.json) | Six of six compound cases passed | Separate diagnostic examples outside the frozen 10,000 |
| [Frozen software inputs](randomized/Protocol.md) | 10,000/10,000 strict checks, including 2,000 safe commands | Locally fixed generator and expectations, synthetic state after perception |
| [Controls](randomized/summary.json) | Holding instead of escaping passed 8,750/10,000. Legacy comparison passed 4,000/10,000 strict checks, 7,100 motion checks | Same inputs. Legacy lacks takeover and fusion capabilities. |
| [Recorded crossings](../phase11/README.md) | 100/100 original cases verified in Docker | Previously studied cases, no new flights in the replay |
| [Operator](../phase7/handover/README.md) | 11/11 transfers within five seconds, 10/11 complete exercises | One prepared operator in simulation |
| [Public benchmark](../phase12/README.md) | 37/37 hazards stopped and 11/11 safe cases allowed | Separate synthetic adapter. The reference rule guard also passed all 48. |

The 2,000 concurrent fault and approaching-obstacle checks overlap the 10,000 software inputs. The outputs of three policies give 30,000 records. The simulator and software tests do not establish physical stopping distances or independently authenticated control.

## Offline review

From a fresh extraction at the folder containing README.md, use Python 3.10+ and Bash on Linux. Node.js is optional for the two script checks. Neither check renders pixels in a browser.

```bash
bash verify.sh
python3 -B benchmarks/check_release.py
sha256sum -c docs/phase13/randomized/results.sha256
python3 -B docs/phase13/randomized/audit.py
python3 -B docs/phase13/analysis/build.py --check
# The flight replay also requires NumPy
python3 -B docs/phase13/flight/replay.py
node benchmarks/check_explorer.js
node benchmarks/dashboard_test.js
```

The [randomized protocol](randomized/README.md) distinguishes auditing saved decisions from executing the supervisor. The [replay guide](Docker.md) explains the Docker environment and its limitations.
