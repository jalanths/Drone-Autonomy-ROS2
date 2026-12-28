# Linux amd64, CPython 3.10 slim bookworm. Recorded simulation only.
FROM python:3.10-slim-bookworm@sha256:db6ee5170ebce0f4d165af242e8e77addc08bd9ffc37e8b1815752cf027aa4f8
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
WORKDIR /replay
COPY docs/phase12/replay-requirements.txt /replay/
RUN python -m pip install --disable-pip-version-check --no-cache-dir --only-binary=:all: --no-deps --require-hashes -r replay-requirements.txt
COPY benchmarks/crossings.py benchmarks/replay_crossings.py ./benchmarks/
COPY docs/phase7/trajectories.zip docs/phase7/validation-crossings.json ./docs/phase7/
COPY scripts/retrace/check.py scripts/retrace/experiment.py scripts/retrace/crossing.csv ./scripts/retrace/
COPY scripts/run_mission.sh ./scripts/
COPY src/drone_autonomy/package.xml ./src/drone_autonomy/
COPY docs/phase12/replay.py ./docs/phase12/
USER 65532:65532
ENTRYPOINT ["python", "-B", "docs/phase12/replay.py"]
