# Reproduce the recorded evidence on another computer

**Status.** This kit supports an independent check. A second computer and an independent reviewer have not yet returned a receipt. A repeat on the development laptop is a local consistency check.

The [correction audit](../correction/README.md) checks the active build separately from the 500 original flights. The verifier applies the reverse patch only in temporary copies and verifies the exact archived source digest. Allow 1 GB for extraction and temporary files. A corrected run never overrides an earlier verdict.

## 1. Prepare a fresh copy

Use an x86-64 Linux host with CPython 3.10, venv, Bash, GNU coreutils, GNU patch, unzip and Node.js 18 or later. A browser can open the explorer separately. This path needs no ROS, autopilot, device access or simulator. Use an unprivileged account. No flight commands are sent.

Get the release archive and checksum from the same revision and compare the digest with a trusted copy. Use an empty directory. Ensure the receipt filename does not already exist.

```bash
sha256sum -c Drawerrr-2026.zip.sha256
unzip -q Drawerrr-2026.zip
cd Drawerrr-2026
python3.10 -m venv ../audit-env
../audit-env/bin/python -m pip install --disable-pip-version-check --no-deps --only-binary=:all: --require-hashes -r docs/phase12/replay-requirements.txt
```

Only the dependency installation requires network access. For an offline setup, first download the pinned wheel on another Linux amd64 system with CPython 3.10 using `python3.10 -m pip download --only-binary=:all: --no-deps --require-hashes -r docs/phase12/replay-requirements.txt -d ../wheels`. Transfer that folder and add `--no-index --find-links ../wheels` to the install command.

## 2. Run the offline audit

```bash
../audit-env/bin/python -B docs/phase14/reproduction/verify.py ../receipt.json
```

Keep the terminal output, exit status and receipt. The command checks input hashes, replays archived trajectories, checks the recorded synthetic decisions against their protocols and exercises the dashboard scripts. No ROS graph is started. The historical warnings are expected. A successful verification means the recorded results agree, including any adverse outcomes. Consult [the outcome table](../Results.md) for actual pass counts.

The receipt includes UTC time, Python version, architecture, input manifest digest and per-step status. Output hashes can differ with platform and runtime. On failure, preserve the receipt and the failing step's output. Use a new receipt path on another attempt. Never change thresholds or replace failed records.

## 3. Record independence

The person repeating the audit should state whether a different physical host and a clean extraction were used. Include the archive digest, OS release, Node.js and NumPy versions, discrepancies, and any assistance or edits needed. Review locally with the [technical review form](../review/Report.md) before sharing. The receipt does not prove who ran it or on what physical machine. Do not include hostnames, personal addresses or access credentials.

## Automated checks

The [workflow](../../../.github/workflows/recorded-evidence.yml) uses a read-only checkout, a hash-pinned NumPy wheel and the same audit command. It compares tracked source paths with the packaged ZIP first. That comparison needs Git and a full release checkout. It cannot run inside a ZIP that excludes its own archive. The only intentional file edit inside the bundle is removal of the README line linking to itself.

The workflow targets pushes to the competition branch and supports manual dispatch when available. No live simulator, secrets, publication or submission steps are required. Local linting and local job commands are distinct from a hosted GitHub Actions run. The older [Docker path](../../phase13/Docker.md) covers only 100 historical recordings.

## January 1 follow-up

The offline audit also checks the [additional scripted attempts and crossing batch](../followup/README.md) and compiles the revised operator prompts against temporary fixtures. It does not launch ROS or enroll a participant. The earlier [hosted job for release 51e285e](https://github.com/jalanths/Drone-Autonomy-ROS2/actions/runs/52718668816) checked its own ZIP and archived data. That hosted job predates the January additions. It provides no independent operator or hardware validation.
