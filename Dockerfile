# syntax=docker/dockerfile:1
# Loop Engine container image.
#
# The build stage installs the pinned micromamba/Python CAD/FEA/drawing
# environment, builds the release engine, and runs the full quick verification
# before the runtime image is assembled. The runtime image is non-root and
# contains the engine, pinned Python environment, adapters, schemas, examples,
# scripts, tests, and docs needed for the smoke test and adapter tests:
#   docker build -t loop-engine:release .
#   docker run --rm --entrypoint bash loop-engine:release scripts/smoke_test.sh
#
# The local authoring host had no Docker engine; GitHub Actions builds this
# image and runs the smoke and adapter tests in the `docker` job.
# Base image tags are not digest-pinned here. The Python environment is pinned
# by scripts/environment.lock.txt, and micromamba 2.10.0 is pinned by URL and
# SHA-256 in scripts/setup_toolchain.sh.

# Build stage: install runtime libraries, locked Python environment, release
# binary, and prove the tree with quick verification.
FROM rust:1.101-bookworm AS build
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates curl bzip2 python3 \
        libgl1 libglu1-mesa libgomp1 libxrender1 libxext6 libsm6 libx11-6 \
        libxft2 libfontconfig1 libegl1 libxkbcommon0 libdbus-1-3 \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /src
COPY . .
RUN bash scripts/setup_toolchain.sh
RUN bash scripts/verify_all.sh --quick --with-generators

# Runtime stage: non-root, no compilers, no package manager cache.
FROM debian:bookworm-slim AS runtime
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        bash ca-certificates python3 libgl1 libglu1-mesa libgomp1 libxrender1 libxext6 \
        libsm6 libice6 libx11-6 libxft2 libfontconfig1 libegl1 libxkbcommon0 \
        libdbus-1-3 \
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
COPY --from=build /src/gate0 /app/gate0
COPY --from=build /src/scripts /app/scripts
COPY --from=build /src/docs /app/docs
COPY --from=build /src/README.md /src/LICENSE /src/THIRD_PARTY_NOTICES.md /src/AGENTS.md /app/
RUN chmod +x /app/scripts/*.sh 2>/dev/null || true; chown -R loop:loop /app /home/loop

ENV LOOP_ADAPTER_ROOT=/app/adapters \
    LOOP_PYTHON=/opt/loop-tools/gate0-env/bin/python \
    LOOP_PYTHON_LIB=/opt/loop-tools/gate0-env/lib \
    LD_LIBRARY_PATH=/opt/loop-tools/gate0-env/lib \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    HOME=/home/loop \
    XDG_CACHE_HOME=/home/loop/.cache

USER loop

ENTRYPOINT ["/usr/local/bin/loop-engine"]
CMD ["--help"]
