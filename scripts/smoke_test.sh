#!/usr/bin/env bash
# Fast (<30 s) environment and wiring smoke test. Does not run heavy gates.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TOOLS_DIR="${LOOP_TOOLS_DIR:-/tmp/loop-tools}"
ENV_DIR="${LOOP_ENV_DIR:-$TOOLS_DIR/gate0-env}"
PYTHON="${LOOP_PYTHON:-$ENV_DIR/bin/python}"
PYTHON_LIB="${LOOP_PYTHON_LIB:-$ENV_DIR/lib}"
ADAPTER_ROOT="${LOOP_ADAPTER_ROOT:-$ROOT/adapters}"
PY_ENV="$(cd "$(dirname "$PYTHON")/.." 2>/dev/null && pwd || true)"

export LD_LIBRARY_PATH="$PYTHON_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export LOOP_ADAPTER_ROOT="$ADAPTER_ROOT"
export LOOP_PYTHON="$PYTHON"
export LOOP_PYTHON_LIB="$PYTHON_LIB"
export PATH="${PY_ENV:+$PY_ENV/bin:}${HOME}/.cargo/bin:${PATH}"

BINARY="$ROOT/target/release/loop-engine"
[ -x "$BINARY" ] || { echo "[smoke] FAIL: missing $BINARY; run cargo build --release -p loop-engine" >&2; exit 1; }
[ -x "$PYTHON" ] || { echo "[smoke] FAIL: missing Python at $PYTHON; run scripts/setup_toolchain.sh" >&2; exit 1; }
[ -d "$PYTHON_LIB" ] || { echo "[smoke] FAIL: missing Python lib dir $PYTHON_LIB" >&2; exit 1; }
[ -d "$ADAPTER_ROOT" ] || { echo "[smoke] FAIL: missing adapter root $ADAPTER_ROOT" >&2; exit 1; }

echo "[smoke] engine: $("$BINARY" --version)"
"$BINARY" evaluate --help >/dev/null
"$BINARY" evaluate-assembly --help >/dev/null
"$BINARY" qualify-component --help >/dev/null
"$BINARY" mcp --help >/dev/null

echo "[smoke] Python CAD/FEA/drawing imports"
"$PYTHON" - <<'PY'
import sys
print("python", sys.version.split()[0])
import cadquery, ezdxf, numpy, reportlab, pypdf, pytest  # noqa: F401
print("cadquery", cadquery.__version__, "ezdxf", ezdxf.__version__, "reportlab", reportlab.Version)
PY

for tool in gmsh ccx; do
  command -v "$tool" >/dev/null 2>&1 || { echo "[smoke] FAIL: $tool not on PATH" >&2; exit 1; }
done
echo "[smoke] gmsh and ccx are on PATH"

echo "[smoke] fast adapter tests (missing/corrupt STEP and malformed request fail closed)"
(cd "$ADAPTER_ROOT/assembly_integrity" && \
  "$PYTHON" -m pytest test_assembly_integrity_adapter.py -q \
    -k "missing_step or corrupt_step or malformed_request")

echo "[smoke] PASS"
