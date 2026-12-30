#!/usr/bin/env bash
# Verify the Rust workspace, all 11 adapter test suites, vehicle planner/detail
# tests, optional cross-adapter verification, optional generators, and
# (unless --quick) the heavy G6 and G7 real gates.
#
# Usage:
#   scripts/verify_all.sh [--quick|--skip-heavy] [--with-generators]
#
# Quick mode is not a release sign-off: it deliberately does not run G6/G7.
# Env overrides:
#   LOOP_TOOLS_DIR, LOOP_ENV_DIR, LOOP_PYTHON, LOOP_PYTHON_LIB,
#   LOOP_ADAPTER_ROOT, LOOP_GATE_TIMEOUT (seconds, default 3600).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

QUICK=0
WITH_GENERATORS=0
while [ "$#" -gt 0 ]; do
  case "$1" in
    --quick|--skip-heavy) QUICK=1 ;;
    --full) QUICK=0 ;;
    --with-generators) WITH_GENERATORS=1 ;;
    -h|--help)
      sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *)
      echo "[verify] unknown argument: $1 (try --help)" >&2
      exit 2
      ;;
  esac
  shift
done

if [ -f "$HOME/.cargo/env" ]; then
  # shellcheck disable=SC1090
  . "$HOME/.cargo/env"
fi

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

step() { printf '\n[verify] %s\n' "$*"; }
fail() { echo "[verify] FAIL: $*" >&2; exit 1; }

[ -x "$PYTHON" ] || fail "Python environment not found at $PYTHON; run scripts/setup_toolchain.sh or set LOOP_PYTHON/LOOP_PYTHON_LIB"
[ -d "$PYTHON_LIB" ] || fail "Python library directory not found at $PYTHON_LIB"
[ -d "$ADAPTER_ROOT" ] || fail "adapter root not found at $ADAPTER_ROOT"
command -v cargo >/dev/null 2>&1 || fail "cargo not found; install Rust or run scripts/setup_toolchain.sh"

step "Environment"
echo "repo:         $ROOT"
echo "python:       $PYTHON"
echo "python lib:   $PYTHON_LIB"
echo "adapter root: $ADAPTER_ROOT"
echo "mode:         $([ "$QUICK" -eq 1 ] && echo 'quick (G6/G7 skipped)' || echo 'full (G6 + G7)')"

step "Rust workspace tests"
cargo test --workspace

step "Rust release build"
cargo build --release -p loop-engine

step "Smoke test"
timeout 90 bash "$ROOT/scripts/smoke_test.sh"

step "Adapter test suites (one folder/process at a time)"
ADAPTER_TESTS=(
  "cad_build:test_adapter.py"
  "cad_check:test_cad_check_adapter.py"
  "fea_solve:test_adapter.py"
  "draw:test_adapter.py"
  "assembly_build:test_adapter.py"
  "assembly_check:test_assembly_check_adapter.py"
  "assembly_integrity:test_assembly_integrity_adapter.py"
  "assembly_interference:test_assembly_interference_adapter.py"
  "assembly_kinematics:test_adapter.py"
  "vehicle_fea:test_adapter.py"
  "assembly_draw:test_adapter.py"
)
for entry in "${ADAPTER_TESTS[@]}"; do
  dir="${entry%%:*}"
  test_file="${entry#*:}"
  [ -f "$ADAPTER_ROOT/$dir/$test_file" ] || fail "missing adapter test: $ADAPTER_ROOT/$dir/$test_file"
  echo "--- $dir/$test_file"
  # Run every test file in the adapter folder so new regression tests cannot
  # be skipped by a stale allow-list.
  (cd "$ADAPTER_ROOT/$dir" && "$PYTHON" -m pytest -q)
done

step "Vehicle planner and detail tests"
[ -f "$ROOT/examples/vehicles/test_vehicle_planner.py" ] || fail "missing vehicle planner test: examples/vehicles/test_vehicle_planner.py"
(cd "$ROOT/examples/vehicles" && "$PYTHON" -m pytest -q)

if [ -d "$ROOT/tests/verification" ]; then
  shopt -s nullglob
  verif_tests=("$ROOT"/tests/verification/test_*.py)
  shopt -u nullglob
  if [ "${#verif_tests[@]}" -gt 0 ]; then
    step "Cross-adapter verification tests"
    "$PYTHON" -m pytest "$ROOT/tests/verification" -q
  fi
fi

if [ "$WITH_GENERATORS" -eq 1 ]; then
  step "Generator determinism checks"
  GEN_FILES=(
    "schemas/examples/assemblies/bicycle.json"
    "schemas/examples/assemblies/car.json"
    "schemas/examples/assemblies/truck.json"
    "schemas/examples/assemblies/boeing_757_200.json"
    "schemas/examples/assemblies/airbus_a380_800.json"
  )
  BACKUP="$(mktemp -d)"
  restore_generators() {
    cp -f "$BACKUP"/*.json "$ROOT/schemas/examples/assemblies/" 2>/dev/null || true
    rm -rf "$BACKUP"
  }
  for file in "${GEN_FILES[@]}"; do
    [ -f "$ROOT/$file" ] || { restore_generators; fail "missing generated pack: $file"; }
    cp "$ROOT/$file" "$BACKUP/"
  done
  BEFORE="$(sha256sum "${GEN_FILES[@]}")"
  if ! "$PYTHON" "$ROOT/examples/vehicles/generate_road_vehicles.py"; then
    restore_generators
    fail "road-vehicle generator self-check failed"
  fi
  if ! "$PYTHON" "$ROOT/examples/vehicles/generate_airliners.py"; then
    restore_generators
    fail "airliner generator self-check failed"
  fi
  AFTER="$(sha256sum "${GEN_FILES[@]}")"
  restore_generators
  [ "$BEFORE" = "$AFTER" ] || fail "generator output differs from the checked-in packs; restore/inspect the generated JSON"
  echo "generators are deterministic and match checked-in packs"
fi

if [ "$QUICK" -eq 1 ]; then
  echo
  echo "[verify] QUICK VERIFICATION PASSED (Rust, smoke, 11 adapter suites, planner/detail, verification, optional generators)."
  echo "[verify] G6 and G7 were NOT run. This is not a release sign-off."
  exit 0
fi

G6="$ROOT/tests/gates/run_assembly_gates.py"
G7="$ROOT/tests/gates/run_qualification_gate.py"
GATE_TIMEOUT="${LOOP_GATE_TIMEOUT:-3600}"
[ -f "$G6" ] || fail "missing G6 harness: $G6"
[ -f "$G7" ] || fail "missing G7 harness: $G7 (do not skip heavy gates in full mode)"

step "Gate G6: seven-stage pack pipeline (default interference passes; overlap negative fails closed) + negatives + MCP repair loop"
echo "timeout: ${GATE_TIMEOUT}s"
timeout "$GATE_TIMEOUT" "$PYTHON" "$G6"

step "Gate G7: plate qualification from each vehicle pack"
timeout "$GATE_TIMEOUT" "$PYTHON" "$G7"

echo
echo "[verify] FULL VERIFICATION PASSED (Rust, smoke, 11 adapter suites, planner/detail, verification, G6, G7)."
