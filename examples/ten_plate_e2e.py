#!/usr/bin/env python3
"""Run the ten Gate 0 mounting plates through the real MCP loop.

Each plate starts with its original Gate 0 thickness. If the deterministic
constraints fail, the rule-based agent raises the thickness and evaluates
again. A plate counts as passed only when finalize_design succeeds on a
full-chain passing manifest. Results are cached per plate so batches can be
resumed without losing work.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from closed_loop_agent import ROOT, load_json, run_session  # noqa: E402


def make_spec(example: dict[str, Any]) -> dict[str, Any]:
    return {
        "schema": "loop.design-spec.v1",
        "family": "mounting_plate",
        "material_id": "steel_1018_nominal",
        "parameters": {
            "length_m": float(example["length_m"]),
            "width_m": float(example["width_m"]),
            "thickness_m": float(example["thickness_m"]),
            "corner_radius_m": float(example["corner_radius_m"]),
            "hole_diameter_m": float(example["hole_diameter_m"]),
            "hole_inset_m": float(example["hole_inset_m"]),
            "hole_count": int(example["hole_count"]),
        },
    }


def compact_result(plate_id: str, example: dict[str, Any], result: dict[str, Any]) -> dict[str, Any]:
    manifest = result.get("final_manifest") or {}
    passed = bool(result.get("ok") and result.get("finalized") and manifest.get("passed"))
    return {
        "plate_id": plate_id,
        "label": example.get("label"),
        "ok": passed,
        "finalized": bool(result.get("finalized")),
        "attempt_count": result.get("attempt_count"),
        "initial_thickness_mm": round(float(example["thickness_m"]) * 1000.0, 3),
        "final_thickness_mm": round(
            float((result.get("final_design") or make_spec(example))["parameters"]["thickness_m"]) * 1000.0, 3
        ),
        "elapsed_s": result.get("elapsed_s"),
        "error": result.get("error"),
        "final_manifest_path": result.get("final_manifest_path"),
        "final_status": manifest.get("overall_status"),
        "manifest_passed": manifest.get("passed"),
        "skipped_stages": manifest.get("skipped_stages"),
        "metrics": manifest.get("metrics"),
        "attempts": [
            {
                "attempt": a.get("attempt"),
                "thickness_mm": round(float(a.get("spec_thickness_m", 0.0)) * 1000.0, 3),
                "status": a.get("status"),
                "passed": a.get("passed"),
                "elapsed_s": a.get("elapsed_s"),
                "violations": a.get("violations"),
                "failed_stages": a.get("failed_stages"),
                "metrics": a.get("metrics"),
            }
            for a in result.get("attempts", [])
        ],
    }


def summarize(records: list[dict[str, Any]], out_dir: Path) -> dict[str, Any]:
    records = sorted(records, key=lambda r: r["plate_id"])
    passed = sum(1 for r in records if r.get("ok"))
    return {
        "schema": "loop.gates.ten_plate_e2e.v1",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "criterion": "at least 8 of 10 plates pass and finalize through the real MCP loop",
        "plates_selected": len(records),
        "plates_run": len(records),
        "passed": passed,
        "failed": len(records) - passed,
        "meets_8_of_10": passed >= 8 and len(records) == 10,
        "total_elapsed_s": round(sum(float(r.get("elapsed_s") or 0.0) for r in records), 3),
        "results": records,
    }


def write_summary(out_dir: Path, records_by_id: dict[str, dict[str, Any]], summary_out: Path) -> dict[str, Any]:
    summary = summarize(list(records_by_id.values()), out_dir)
    summary_out.parent.mkdir(parents=True, exist_ok=True)
    summary_out.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plates", default="", help="comma-separated plate ids or prefixes (e.g. plate-01,plate-02)")
    parser.add_argument("--all", action="store_true", help="run all ten plates")
    parser.add_argument("--force", action="store_true", help="ignore cached per-plate results")
    parser.add_argument("--out-dir", default=str(ROOT / ".runs/gates/e2e_ten"))
    parser.add_argument("--summary-out", default=str(ROOT / ".runs/gates/e2e_ten/summary.json"))
    parser.add_argument("--sessions-dir", default=str(ROOT / ".runs/gates/e2e_ten/sessions"))
    parser.add_argument("--timeout", type=float, default=420.0)
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    summary_out = Path(args.summary_out)
    sessions_dir = Path(args.sessions_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    examples = load_json(ROOT / "gate0/examples.json")["examples"]
    by_id = {e["id"]: e for e in examples}
    constraints = load_json(ROOT / "schemas/examples/constraints.json")
    constraints["max_iterations"] = 6
    analysis = load_json(ROOT / "schemas/examples/analysis-spec.json")

    if args.all or not args.plates:
        selected = [e["id"] for e in examples]
    else:
        tokens = [t.strip() for t in args.plates.split(",") if t.strip()]
        selected = []
        for token in tokens:
            matches = [pid for pid in by_id if pid == token or pid.startswith(token)]
            if not matches:
                print(f"unknown plate selector: {token}", file=sys.stderr)
                return 2
            selected.extend(matches)
        selected = list(dict.fromkeys(selected))

    records: dict[str, dict[str, Any]] = {}
    # Load existing cache for all plates so the aggregate stays complete.
    for pid in by_id:
        cache = out_dir / f"{pid}.json"
        if cache.is_file():
            try:
                records[pid] = load_json(cache)
            except Exception:
                pass

    for pid in selected:
        cache = out_dir / f"{pid}.json"
        if cache.is_file() and not args.force:
            cached = records.get(pid)
            if cached and cached.get("ok") and cached.get("finalized"):
                print(f"[ten] {pid}: cached PASS ({cached.get('attempt_count')} attempts)", file=sys.stderr)
                continue
        example = by_id[pid]
        spec = make_spec(example)
        print(f"[ten] {pid}: start (initial T={spec['parameters']['thickness_m'] * 1000:.2f} mm)", file=sys.stderr)
        t0 = time.perf_counter()
        try:
            result = run_session(
                spec,
                constraints,
                analysis,
                sessions_dir,
                require_revision=False,
                finalize=True,
                timeout=args.timeout,
            )
        except Exception as exc:  # keep batch results even if one plate hits an error
            result = {
                "ok": False,
                "finalized": False,
                "attempt_count": 0,
                "elapsed_s": round(time.perf_counter() - t0, 3),
                "error": f"{type(exc).__name__}: {exc}",
                "attempts": [],
                "final_design": spec,
            }
        record = compact_result(pid, example, result)
        records[pid] = record
        cache.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
        summary = write_summary(out_dir, records, summary_out)
        print(
            f"[ten] {pid}: {'PASS' if record['ok'] else 'FAIL'} "
            f"attempts={record['attempt_count']} final_T={record['final_thickness_mm']:.2f} mm "
            f"elapsed={record['elapsed_s']:.1f}s total={summary['passed']}/{summary['plates_run']}"
            + (f" error={record['error']}" if record.get("error") else ""),
            file=sys.stderr,
        )

    summary = write_summary(out_dir, records, summary_out)
    print(
        json.dumps(
            {
                "selected": selected,
                "plates_run": summary["plates_run"],
                "passed": summary["passed"],
                "failed": summary["failed"],
                "meets_8_of_10": summary["meets_8_of_10"],
                "total_elapsed_s": summary["total_elapsed_s"],
                "summary_out": str(summary_out),
                "results": [
                    {
                        "plate_id": r["plate_id"],
                        "ok": r["ok"],
                        "attempts": r["attempt_count"],
                        "final_thickness_mm": r["final_thickness_mm"],
                        "elapsed_s": r["elapsed_s"],
                        "error": r.get("error"),
                    }
                    for r in summary["results"]
                ],
            },
            indent=2,
        )
    )
    selected_ok = all(records[pid].get("ok") for pid in selected)
    return 0 if selected_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
