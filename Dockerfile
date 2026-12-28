# syntax=docker/dockerfile:1
# Loop Engine container image.
#
# UNVERIFIED IN THIS ENVIRONMENT: the build host had no Docker engine. Before
# relying on this image, build it on the target platform and run
# `bash scripts/verify_all.sh` inside the container (or at least
# `scripts/smoke_test.sh`). The base image tag and the network downloads in
# scripts/setup_toolchain.sh are not digest-pinned.
#
# Build stage: uses the repository's single toolchain setup script to fetch the
# pinned Python/CAD/FEA environment and build the release binary.
FROM rust:1.101-bookworm AS build
RUN apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates curl bzip2 \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /src
COPY . .
RUN bash scripts/setup_toolchain.sh

# Runtime stage: non-root, no compilers, no package manager cache.
FROM debian:bookworm-slim AS runtime
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates libgl1 libglu1-mesa libgomp1 libxrender1 libxext6 \
        libsm6 libx11-6 libxft2 libfontconfig1 \
    && rm -rf /var/lib/apt/lists/* \
    && useradd --system --uid 10001 --create-home --home-dir /home/loop \
        --shell /usr/sbin/nologin loop \
    && ln -s /opt/loop-tools /tmp/loop-tools
COPY --from=build /tmp/loop-tools /opt/loop-tools
COPY --from=build /src/target/release/loop-engine /app/target/release/loop-engine
RUN ln -s /app/target/release/loop-engine /usr/local/bin/loop-engine

WORKDIR /app
COPY --from=build /src/adapters /app/adapters
COPY --from=build /src/schemas /app/schemas
COPY --from=build /src/examples /app/examples
COPY --from=build /src/tests /app/tests
COPY --from=build /src/scripts /app/scripts
COPY --from=build /src/docs /app/docs
COPY --from=build /src/README.md /src/LICENSE /src/THIRD_PARTY_NOTICES.md /src/AGENTS.md /app/
RUN chmod +x /app/scripts/*.sh 2>/dev/null || true; chown -R loop:loop /app /home/loop

ENV LOOP_ADAPTER_ROOT=/app/adapters \
    LOOP_PYTHON=/opt/loop-tools/gate0-env/bin/python \
    LOOP_PYTHON_LIB=/opt/loop-tools/gate0-env/lib \
    LD_LIBRARY_PATH=/opt/loop-tools/gate0-env/lib \
    HOME=/home/loop

USER loop

ENTRYPOINT ["/usr/local/bin/loop-engine"]
CMD ["--help"]
