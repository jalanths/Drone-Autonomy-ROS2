# Docker replay verification

On December 29, 2026 IST, Docker Engine 27.5.1 built all 13 steps of the unmodified Dockerfile and replayed **100/100 archived crossings**. The flight controller did not run inside this container. These are the December 23 records, separate from the fresh campaign and public harness.

## Reproduce on Linux amd64

From the extracted project root, check the inputs and use the [standard Docker instructions](../phase12/Reproduction.md). Docker Hub and PyPI access are needed for a cold build. Run the replay without network access.

```bash
sha256sum -c docs/phase13/docker-inputs.sha256
docker build --platform linux/amd64 -t drone-records:phase13 .
docker run --rm --platform linux/amd64 --network none --read-only \
  --tmpfs /tmp:rw,nosuid,nodev,noexec,size=256m,mode=1777 \
  --cap-drop ALL --security-opt no-new-privileges drone-records:phase13
```

## Exact local environment

The laptop had no installed Docker service. A disposable QEMU 6.2 x86-64 guest with Linux 6.8.0-40, overlay2, containerd 1.7.25 and runc 1.2.4 ran the Docker daemon. The guest received a clean archive of the project inputs at `7f9806e`. The [input manifest](docker-inputs.sha256) also covers the Dockerfile and ignore rules. The build used the pinned amd64 Python 3.10 image and installed the hash-checked NumPy 2.2.6 wheel. The replay ran as UID/GID 65532.

This guest had no Docker bridge. Only the build used the guest network directly, with `DOCKER_BUILDKIT=0 docker build --network=host --platform linux/amd64 -t drone-records:phase13 .` inside that VM. The run command above is the one exercised. The default bridge build, BuildKit, ARM and a second physical host remain unverified.

The first VM launch lacked the QEMU acceleration module path. After that was corrected Docker reached step five, where the container runtime could not change root from the initial RAM filesystem. Starting the guest from a mounted temporary root fixed that VM setup issue. No Dockerfile or replay threshold changed. Docker warned about legacy builder deprecation, disabled IP forwarding and unavailable swap limits. The guest was powered off after the run.

[Selected build and runtime output](docker-run.txt) · [Replay implementation](../phase12/replay.py)
