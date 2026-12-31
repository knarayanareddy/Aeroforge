#!/usr/bin/env python3
"""Committed strict-mode interference gate for the five vehicle packs.

Each pack is built through the real ``assembly_build`` adapter in a subprocess
and then checked by the independent ``assembly_interference`` adapter with
``LOOP_INTERFERENCE_STRICT=1``. Strict mode runs exact OCC distance on every
unflagged OBB candidate, so ``summary.full_exact_scan`` must be true.

  LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
    /tmp/loop-tools/gate0-env/bin/python tests/gates/run_strict_interference.py

  # One quick pack (writes *.partial.* only) or report regeneration:
  ... tests/gates/run_strict_interference.py --packs bicycle
  ... tests/gates/run_strict_interference.py --report-only

Results: tests/gates/strict_interference_results.json and
tests/gates/STRICT_INTERFERENCE.md for the full five-pack run. A ``--packs``
subset writes ``strict_interference_results.partial.json`` and
``STRICT_INTERFERENCE.partial.md`` so it cannot overwrite full evidence. Each
pack runs in a separate subprocess; the worker loads ``assembly_build`` and
``assembly_interference`` as separate modules in that process (the CLI runs
them as separate processes).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
PYTHON = "/tmp/loop-tools/gate0-env/bin/python"
PYTHON_LIB = "/tmp/loop-tools/gate0-env/lib"
PACK_FILES = {
    "bicycle": "bicycle.json",
    "car": "car.json",
    "truck": "truck.json",
    "boeing_757_200": "boeing_757_200.json",
    "airbus_a380_800": "airbus_a380_800.json",
}
ALL_PACKS = list(PACK_FILES)
RESULTS_PATH = ROOT / "tests" / "gates" / "strict_interference_results.json"
REPORT_PATH = ROOT / "tests" / "gates" / "STRICT_INTERFERENCE.md"
SCHEMA = "loop.strict-interference-gate.v1"


def utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def strict_env() -> dict[str, str]:
    env = dict(os.environ)
    old_lib = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = f"{PYTHON_LIB}:{old_lib}" if old_lib else PYTHON_LIB
    env["LOOP_ADAPTER_ROOT"] = str(ROOT / "adapters")
    env["LOOP_PYTHON"] = PYTHON
    env["LOOP_PYTHON_LIB"] = PYTHON_LIB
    env["PATH"] = f"/tmp/loop-tools/gate0-env/bin:{Path.home() / '.cargo/bin'}:{env.get('PATH', '')}"
    env["LOOP_INTERFERENCE_STRICT"] = "1"
    return env


def worker(pack: str, out_path: Path) -> int:
    """Build one pack and run the real interference adapter in strict mode."""
    import importlib.util

    spec_path = ROOT / "schemas" / "examples" / "assemblies" / PACK_FILES[pack]
    build_dir = ROOT / "adapters" / "assembly_build"
    intf_dir = ROOT / "adapters" / "assembly_interference"

    def load(name: str, path: Path):
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
        return module

    sys.path.insert(0, str(build_dir))
    sys.path.insert(0, str(intf_dir))
    sc = load("spec_contract", build_dir / "spec_contract.py")
    build = load("build_adapter", build_dir / "adapter.py")
    intf = load("intf_adapter", intf_dir / "adapter.py")
    raw = json.loads(spec_path.read_text(encoding="utf-8"))
    spec = sc.validate_spec(raw)
    with tempfile.TemporaryDirectory() as td:
        out = Path(td)
        build.build_assembly(spec, out)
        record = intf.check_interference(spec, out / "assembly.step")
    write_json(out_path, record)
    return 0


def validate_record(pack: str, record: dict[str, Any], elapsed_s: float) -> dict[str, Any]:
    errors: list[str] = []
    summary = record.get("summary") if isinstance(record.get("summary"), dict) else {}
    checks = record.get("checks") if isinstance(record.get("checks"), dict) else {}
    pairs = record.get("pairs") if isinstance(record.get("pairs"), list) else []
    touching = record.get("touching_pairs") if isinstance(record.get("touching_pairs"), list) else []

    if record.get("schema") != "loop.assembly-interference.v1":
        errors.append(f"unexpected schema: {record.get('schema')!r}")
    if record.get("passed") is not True:
        errors.append(f"adapter passed must be true, got {record.get('passed')!r}")
    if record.get("errors"):
        errors.append(f"adapter errors: {record.get('errors')}")
    if set(checks) != {"mapped_solids", "no_interference", "prefilter_complete", "contacts_classified", "required_mates_present"} or any(v is not True for v in checks.values()):
        errors.append(f"checks must be all required checks true, got {checks!r}")
    if not isinstance(record.get("unexpected_contacts"), list):
        errors.append("unexpected_contacts must be reported as a list (flagged, not hidden)")
    if record.get("missing_required_mates"):
        errors.append(f"missing required mates: {record.get('missing_required_mates')[:5]}")
    if summary.get("full_exact_scan") is not True:
        errors.append(f"full_exact_scan must be true in strict mode, got {summary.get('full_exact_scan')!r}")
    pairs_count = summary.get("interference_pairs")
    if not isinstance(pairs_count, int) or isinstance(pairs_count, bool) or pairs_count != 0:
        errors.append(f"interference_pairs must be integer 0, got {pairs_count!r}")
    overlap = summary.get("total_overlap_volume_m3")
    if not finite(overlap) or abs(float(overlap)) > 1e-12:
        errors.append(f"total_overlap_volume_m3 must be zero, got {overlap!r}")
    if pairs:
        errors.append(f"pairs list is not empty ({len(pairs)} entries)")
    if record.get("pairs_truncated") is not False:
        errors.append("pairs_truncated must be false")
    touching_count = summary.get("touching_pairs")
    if not isinstance(touching_count, int) or isinstance(touching_count, bool) or touching_count < 0:
        errors.append(f"touching_pairs must be a non-negative integer, got {touching_count!r}")
    if not isinstance(record.get("touching_truncated"), bool):
        errors.append("touching_truncated must be boolean")
    elif not record.get("touching_truncated") and isinstance(touching_count, int) and len(touching) != touching_count:
        errors.append(f"touching_pairs list length {len(touching)} != summary {touching_count}")
    elif record.get("touching_truncated") and isinstance(touching_count, int) and len(touching) > touching_count:
        errors.append(f"touching_pairs list length {len(touching)} > summary {touching_count}")

    summary_out = {
        key: summary.get(key)
        for key in (
            "full_exact_scan", "interference_pairs", "total_overlap_volume_m3", "touching_pairs",
            "solid_count", "aabb_candidate_pairs", "obb_candidate_pairs", "mesh_flagged_pairs",
            "exact_boolean_pairs", "distance_checked_pairs", "clearance_checked_pairs",
            "minimum_clearance_m", "max_overlap_fraction",
        )
    }
    overlap_pairs = []
    for item in pairs[:50]:
        if isinstance(item, dict):
            overlap_pairs.append({
                key: item.get(key)
                for key in (
                    "component_a", "component_b", "overlap_volume_m3",
                    "overlap_fraction", "source",
                )
                if key in item
            })
        else:
            overlap_pairs.append(item)
    return {
        "pack": pack,
        "ok": not errors,
        "errors": errors,
        "elapsed_s": round(elapsed_s, 3),
        "pairs_list_count": len(pairs),
        "overlap_pairs": overlap_pairs,
        "overlap_pairs_truncated": len(pairs) > len(overlap_pairs),
        "touching_list_count": len(touching),
        "summary": summary_out,
    }


def run_pack(pack: str, timeout: float) -> dict[str, Any]:
    started = time.monotonic()
    with tempfile.TemporaryDirectory() as td:
        out_path = Path(td) / f"{pack}.json"
        cmd = [sys.executable, str(Path(__file__).resolve()), "--worker", pack, str(out_path)]
        try:
            proc = subprocess.run(
                cmd, cwd=str(ROOT), env=strict_env(), capture_output=True, text=True, timeout=timeout,
            )
        except subprocess.TimeoutExpired:
            return {
                "pack": pack,
                "ok": False,
                "errors": [f"strict interference timed out after {timeout:.0f} s"],
                "elapsed_s": round(time.monotonic() - started, 3),
                "pairs_list_count": None,
                "touching_list_count": None,
                "summary": None,
            }
        elapsed = time.monotonic() - started
        if proc.returncode != 0:
            detail = (proc.stderr or proc.stdout or "").strip()[-1500:]
            return {
                "pack": pack,
                "ok": False,
                "errors": [f"worker exited {proc.returncode}: {detail}"],
                "elapsed_s": round(elapsed, 3),
                "pairs_list_count": None,
                "touching_list_count": None,
                "summary": None,
            }
        if not out_path.exists():
            return {
                "pack": pack,
                "ok": False,
                "errors": ["worker did not write a result JSON"],
                "elapsed_s": round(elapsed, 3),
                "pairs_list_count": None,
                "touching_list_count": None,
                "summary": None,
            }
        record = json.loads(out_path.read_text(encoding="utf-8"))
        return validate_record(pack, record, elapsed)


def render_report(results: dict[str, Any]) -> str:
    overall = results.get("overall", {})
    lines = [
        "# Strict interference gate results",
        "",
        f"Generated: {results.get('generated_at', 'unknown')}  ",
        f"Overall: **{'PASS' if overall.get('passed') else 'FAIL'}** "
        f"({overall.get('packs_passed', 0)}/{overall.get('packs_total', 0)} packs passed).  ",
        f"Mode: `{results.get('mode', 'strict')}` (adapter env `LOOP_INTERFERENCE_STRICT=1`; "
        "`summary.full_exact_scan` must be true).",
        "",
    ]
    if results.get("note"):
        lines += [f"Note: {results['note']}", ""]
    lines += [
        "This harness runs the real `assembly_build` adapter and then the independent "
        "`assembly_interference` adapter for each pack. It does not waive overlaps and "
        "does not change the overlap threshold. It is a separate recorded run from G6, "
        "which asserts default fast mode.",
        "",
        "## Command",
        "",
        "```bash",
        "LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \\",
        "  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_strict_interference.py",
        "```",
        "",
        "## Packs",
        "",
        "| Pack | Result | Pairs | Overlap m^3 | Touching | Solids | OBB cand. | Distance-checked | Exact boolean | Time (s) | Errors |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |",
    ]
    for pack in results.get("packs", []):
        s = pack.get("summary") or {}
        lines.append(
            f"| `{pack.get('pack')}` | {'pass' if pack.get('ok') else 'FAIL'} | "
            f"{s.get('interference_pairs')} | {s.get('total_overlap_volume_m3')} | "
            f"{s.get('touching_pairs')} | {s.get('solid_count')} | {s.get('obb_candidate_pairs')} | "
            f"{s.get('distance_checked_pairs')} | {s.get('exact_boolean_pairs')} | "
            f"{pack.get('elapsed_s')} | {pack.get('errors') or 'none'} |"
        )
    failing = [p for p in results.get("packs", []) if p.get("overlap_pairs")]
    if failing:
        lines += ["", "## Failing overlap pairs (first 50 per pack)", ""]
        for pack in failing:
            lines.append(f"### `{pack.get('pack')}`")
            lines.append("")
            lines.append("| Component A | Component B | Overlap m^3 | Fraction |")
            lines.append("| --- | --- | ---: | ---: |")
            for pair in pack.get("overlap_pairs", []):
                if isinstance(pair, dict):
                    lines.append(
                        f"| `{pair.get('component_a')}` | `{pair.get('component_b')}` | "
                        f"{pair.get('overlap_volume_m3')} | {pair.get('overlap_fraction')} |"
                    )
                else:
                    lines.append(f"| {pair} | | | |")
            lines.append("")
    lines += [
        "",
        "## Limits",
        "",
        "- Strict mode removes the tessellated-prefilter approximation for every OBB candidate. "
        "It still uses the same compound-order mapping assumption as `assembly_integrity`.",
        "- Each pack runs in a subprocess, but the worker loads `assembly_build` and "
        "`assembly_interference` as separate modules in that one process; the normal CLI runs "
        "them as separate adapter processes.",
        "- Touching contacts are zero-volume contacts reported separately; they do not fail the check.",
        "- A pass is not a full pairwise clearance or contact-stress acceptance claim, and it is "
        "not a certification, airworthiness, road-legality, or manufacturing release.",
        "- Strict mode is slow on large packs; see the per-pack times above.",
        "",
    ]
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--packs", default=",".join(ALL_PACKS),
                        help="comma-separated pack names (default: all five)")
    parser.add_argument("--timeout", type=float, default=3600.0, help="per-pack timeout in seconds")
    parser.add_argument("--report-only", action="store_true", help="rebuild the Markdown report from saved JSON")
    parser.add_argument("--worker", nargs=2, metavar=("PACK", "OUT_JSON"), help=argparse.SUPPRESS)
    args = parser.parse_args()

    if args.worker:
        return worker(args.worker[0], Path(args.worker[1]))

    if args.report_only:
        if not RESULTS_PATH.exists():
            print(f"missing strict results: {RESULTS_PATH}", file=sys.stderr)
            return 1
        results = json.loads(RESULTS_PATH.read_text(encoding="utf-8"))
        REPORT_PATH.write_text(render_report(results), encoding="utf-8")
        print(f"wrote {REPORT_PATH}")
        return 0

    packs = [p.strip() for p in args.packs.split(",") if p.strip()]
    unknown = [p for p in packs if p not in PACK_FILES]
    if unknown:
        print(f"unknown packs: {unknown}", file=sys.stderr)
        return 2

    records: list[dict[str, Any]] = []
    for pack in packs:
        print(f"[strict] pack {pack}: running...", flush=True)
        record = run_pack(pack, args.timeout)
        records.append(record)
        s = record.get("summary") or {}
        print(
            f"[strict] pack {pack}: {'pass' if record.get('ok') else 'FAIL'} "
            f"pairs={s.get('interference_pairs')} overlap={s.get('total_overlap_volume_m3')} "
            f"touching={s.get('touching_pairs')} full_exact_scan={s.get('full_exact_scan')} "
            f"time={record.get('elapsed_s')}s {record.get('errors') or ''}",
            flush=True,
        )

    passed = sum(1 for r in records if r.get("ok"))
    overall = {
        "passed": bool(records) and passed == len(records),
        "packs_passed": passed,
        "packs_total": len(records),
    }
    results = {
        "schema": SCHEMA,
        "generated_at": utc_now(),
        "mode": "strict",
        "pack_order": list(PACK_FILES),
        "packs": records,
        "overall": overall,
        "limits": [
            "Strict mode runs exact OCC minimum distance on every unflagged OBB candidate; "
            "summary.full_exact_scan must be true.",
            "Touching contacts are reported separately and do not fail the check.",
            "This is a concept-pack interference check, not a full pairwise clearance, "
            "contact-stress, certification, airworthiness, or road-legality sign-off.",
        ],
    }
    full_run = packs == ALL_PACKS
    results_path = RESULTS_PATH if full_run else ROOT / "tests" / "gates" / "strict_interference_results.partial.json"
    report_path = REPORT_PATH if full_run else ROOT / "tests" / "gates" / "STRICT_INTERFERENCE.partial.md"
    results["partial"] = not full_run
    results["packs_requested"] = packs
    write_json(results_path, results)
    report_path.write_text(render_report(results), encoding="utf-8")
    print(json.dumps(overall, indent=2, sort_keys=True))
    print(f"wrote {results_path} and {report_path}")
    return 0 if overall["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
