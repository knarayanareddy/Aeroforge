#!/usr/bin/env bash
# Create the pinned Python CAD/FEA/drawing environment and build the Rust engine.
# Usage: scripts/setup_toolchain.sh
# Env:   LOOP_TOOLS_DIR (default /tmp/loop-tools)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TOOLS="${LOOP_TOOLS_DIR:-/tmp/loop-tools}"
ENV="${LOOP_ENV_DIR:-$TOOLS/gate0-env}"
MAMBA="${TOOLS}/bin/micromamba"
MAMBA_VERSION="2.10.0"
MAMBA_URL="https://micro.mamba.pm/api/micromamba/linux-64/${MAMBA_VERSION}"
MAMBA_SHA256="ac4e93e4e20c41525042e7c789efc6a3a615a954dfed52afebe83ddafe4199ad"
# Exact conda package URLs exported from the verified environment. Keep this
# file in sync with the tested env: each line is one pinned package build.
# Do not URL-encode the `!` in the x264 filename as `%21`: micromamba 2.10.0
# crashes immediately on that explicit-spec form. The raw `!` URL works.
LOCK="$ROOT/scripts/environment.lock.txt"

mkdir -p "$TOOLS/bin"

if [ ! -x "$ENV/bin/python" ]; then
  [ -s "$LOCK" ] || { echo "[setup] missing explicit lock file: $LOCK" >&2; exit 1; }
  if [ ! -x "$MAMBA" ]; then
    echo "[setup] downloading micromamba ${MAMBA_VERSION}"
    curl -fsSL "$MAMBA_URL" -o "$TOOLS/micromamba.tar.bz2" || {
      echo "[setup] cannot download micromamba ${MAMBA_VERSION}" >&2
      exit 1
    }
    printf '%s  %s\n' "$MAMBA_SHA256" "$TOOLS/micromamba.tar.bz2" | sha256sum -c - || {
      echo "[setup] micromamba checksum mismatch" >&2
      exit 1
    }
    tar -xjf "$TOOLS/micromamba.tar.bz2" -C "$TOOLS" bin/micromamba
  fi
  GOT_MAMBA="$("$MAMBA" --version 2>/dev/null | head -1)"
  [ "$GOT_MAMBA" = "$MAMBA_VERSION" ] || {
    echo "[setup] expected micromamba ${MAMBA_VERSION}, got ${GOT_MAMBA:-unknown}" >&2
    exit 1
  }
  echo "[setup] creating Python 3.11 CAD/FEA/drawing environment at $ENV"
  echo "[setup] using $(wc -l < "$LOCK") pinned package URLs from scripts/environment.lock.txt"
  MAMBA_ROOT_PREFIX="$TOOLS/mamba" "$MAMBA" create -y --no-rc -p "$ENV" --file "$LOCK" \
    > "$TOOLS/mamba-create.log" 2>&1 || {
      tail -60 "$TOOLS/mamba-create.log"
      exit 1
    }
fi

echo "[setup] checking Python adapter imports"
LD_LIBRARY_PATH="$ENV/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" "$ENV/bin/python" - <<'PY'
import sys
print("python", sys.version.split()[0])
import cadquery, ezdxf, numpy, reportlab, pypdf, pytest
print("cadquery", cadquery.__version__)
print("ezdxf", ezdxf.__version__)
print("reportlab", reportlab.Version)
PY

echo "[setup] checking gmsh and ccx"
LD_LIBRARY_PATH="$ENV/lib" "$ENV/bin/gmsh" --version | head -1
CCX_OUT="$("$ENV/bin/ccx" -v 2>&1 || true)"
CCX_VER="$(printf '%s\n' "$CCX_OUT" | grep -m1 'Version' || true)"
echo "${CCX_VER:-ccx present at $ENV/bin/ccx}"

if ! command -v cargo >/dev/null 2>&1; then
  if [ -f "$HOME/.cargo/env" ]; then
    # shellcheck disable=SC1090
    . "$HOME/.cargo/env"
  else
    echo "[setup] installing Rust (minimal profile)"
    curl -fsSL https://sh.rustup.rs -o /tmp/rustup-init.sh
    sh /tmp/rustup-init.sh -y --profile minimal >/dev/null
    # shellcheck disable=SC1090
    . "$HOME/.cargo/env"
  fi
fi

echo "[setup] building release binary"
cd "$ROOT"
cargo build --release -p loop-engine

cat <<EOF

Toolchain ready.

Add to your shell if the paths differ:
  export LOOP_PYTHON="$ENV/bin/python"
  export LOOP_PYTHON_LIB="$ENV/lib"

Run the loop:
  target/release/loop-engine evaluate \\
    --spec schemas/examples/design-spec.json \\
    --analysis schemas/examples/analysis-spec.json \\
    --constraints schemas/examples/constraints.json \\
    --out .runs/demo
EOF
