# Jury quick start • replay 100 recorded crossings

Start in the extracted project root beside the Dockerfile. This target reads archived Gazebo and ArduCopter SITL data. It does not start ROS, contact a flight controller, fly new missions or run the official competition harness. No GPU, graphical desktop, ROS installation or device mount is required for replay.

## Option A • Linux amd64 Docker

The build needs access to Docker Hub and PyPI. The replay itself runs offline. Use a Linux amd64 Docker engine, or an existing engine with amd64 emulation. Native ARM wheels are outside this lock.

```bash
docker build --platform linux/amd64 -t drone-records:phase12 .
docker run --rm --platform linux/amd64 --network none --read-only \
  --tmpfs /tmp:rw,nosuid,nodev,noexec,size=256m,mode=1777 \
  --cap-drop ALL --security-opt no-new-privileges \
  drone-records:phase12
```

Expected output on success, exit code 0

```text
Verified 100 recorded crossings including trajectory and contact gates
Recorded simulator replay: 100/100 passed. No new flights.
```

The [Dockerfile](../../Dockerfile) pins the amd64 Python 3.10 Bookworm image by manifest digest. The [wheel lock](replay-requirements.txt) pins NumPy 2.2.6 and its CPython 3.10 Linux x86-64 SHA-256. The [build context](../../.dockerignore) includes only named inputs. The fixture copies a package directory and mission script into temporary storage. A package descriptor provides that directory. No flight controller implementation is required inside this image. The replay uses UID and GID 65532. Only temporary space is needed for extracting the traces.

## Option B • Python without Docker

On Linux x86-64 with CPython 3.10, venv and pip available, use an isolated environment outside the repository. Downloading the wheel needs network access unless a local wheel cache is available.

```bash
envdir="$(mktemp -d)"
python3.10 -m venv "$envdir"
"$envdir/bin/python" -m pip install --only-binary=:all: --no-deps --require-hashes -r docs/phase12/replay-requirements.txt
OPENBLAS_NUM_THREADS=1 "$envdir/bin/python" -B docs/phase12/replay.py
```

If the exact dependency is already installed, the last command can instead use `python3.10` directly. Keep the project tree intact. The checker resolves inputs relative to its file location.

## What counts as success?

The [archived scorer](../../benchmarks/replay_crossings.py) reconstructs the 100-case plan with seed 71221, checks the generated scorer hash and compares each trace's four file hashes against the [recorded report](../phase7/validation-crossings.json). It recomputes trajectory and contact gates and requires the same detailed verdicts. The [entry point](replay.py) also requires 100 positive archived verdicts. A matching record of failure cannot give this wrapper a successful exit.

A mismatch stops the run. Keep the error, revision and case ID. Restore a matching source and evidence snapshot instead of regenerating expected values. For a missing COPY source, build at the root with hidden files included. For a read-only filesystem error, retain the writable temporary mount. If the wheel hash fails, check the platform and the downloaded artifact. Do not disable the hash requirement.

## Docker verification history

The [Phase 13 engine run](../phase13/Docker.md) built the unchanged Dockerfile in a disposable amd64 VM and passed all 100 archived crossings with the offline runtime flags. The table below describes the earlier Phase 12 checks only.

## What Phase 12 exercised locally

The source snapshot was `4bf3de84a1446bf26923a55f0ae671546d1ae69d` plus the separate Phase 12 replay files. The pinned Docker Hub manifest, four layers and NumPy wheel were downloaded and checked against their digests. The Python filesystem was reconstructed in a temporary folder, omitting unsafe or absolute links and restoring the dynamic loader link. The wheel was installed from local storage with hash checking. An initial read-only install prevented the f2py executable from being written. Installation completed with the temporary image's Python prefix writable during setup only.

| Check | Observation |
|---|---|
| Pinned Python filesystem with only the Dockerfile COPY inputs, Bubblewrap, network isolated, read-only inputs, temporary scratch, UID/GID 65532 | Exit 0, 100/100 recorded crossings passed |
| Fresh CPython 3.10 venv inside the same isolated image filesystem, local pinned wheel with --no-index | Exit 0, 100/100 archived cases again. The host interpreter lacked ensurepip. This is the same sample set. |
| Disposable archive with a newline appended to case000/motion.csv, otherwise same replay | Exit 1, expected rejection naming case000 motion.csv |
| Docker build, Docker runtime flags, Docker ignore processing and ARM emulation | Not executed. No Docker CLI or daemon was available. |

The temporary filesystem check exercises the payload without Docker. It cannot establish that Docker built the image, that a fresh simulator reproduces these trajectories or that the original data is independent of the submitted code. The temporary modified archive is excluded from the release.

## Beyond this replay

* **ROS unit and callback suites** require a separate ROS 2 Humble environment with rclpy, ROS message packages, MAVROS interfaces, NumPy and pytest. See the [dependency list](../phase6/setup/packages.txt) and [tests](../../src/drone_autonomy/test). Set up the ROS environment and source the built workspace before running the ROS suites. Their counts are separate from the 100 crossing records.
* **Live simulation** needs Ubuntu 22.04 amd64, Gazebo Classic 11, the ArduPilot Classic plugin, ArduCopter SITL, MAVROS, Nav2, models and geoid data. See [simulator preparation and isolation](../phase6/REPRODUCE.md) and [source manifest](../phase7/candidate.sha256). Keep the simulator isolated from physical flight hardware. The Docker target supplies none of those services.
* **Human transfer** has separate [operator evidence](../phase7/handover/README.md). Replay does not generate new human observations. The [Phase 11 review](../phase11/index.html) displays the archived margins and limitations.
