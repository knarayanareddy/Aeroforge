#!/usr/bin/env python3
"""Rule-based agent that closes the assembly build -> QA revision loop over MCP.

It starts with the car pack but a too-short envelope (4.0 m instead of 4.70 m).
The real MCP `evaluate_assembly` tool returns a failed manifest. The agent reads
the deterministic violations, repairs the envelope, evaluates again, and
requires a passing manifest. No LLM decides pass or fail.
"""
from __future__ import annotations

import argparse
import copy
import json
import os
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from closed_loop_agent import ROOT, McpClient, load_json  # noqa: E402

DEFAULT_SPEC = ROOT / "schemas/examples/assemblies/car.json"
BAD_LENGTH_M = 4.0


def find_stage(manifest: dict[str, Any], name: str) -> dict[str, Any]:
    for stage in manifest.get("stages", []):
        if isinstance(stage, dict) and stage.get("name") == name:
            return stage
    return {}


def failed_checks(manifest: dict[str, Any]) -> list[str]:
    qa = manifest.get("qa") or {}
    checks = qa.get("checks") or {}
    return sorted(name for name, passed in checks.items() if passed is not True)


def has_failed_assembly_check(manifest: dict[str, Any]) -> bool:
    stage = find_stage(manifest, "assembly_check")
    if stage.get("status") == "failed":
        return True
    qa = manifest.get("qa") or {}
    return qa.get("passed") is False


def run_agent(spec: dict[str, Any], sessions_dir: Path, timeout: float) -> dict[str, Any]:
    """Run the real MCP loop. Returns a JSON-serializable summary."""
    started = time.perf_counter()
    sessions_dir.mkdir(parents=True, exist_ok=True)
    log_path = sessions_dir / f"mcp-assembly-{os.getpid()}-{time.time_ns()}.log"
    client = McpClient(sessions_dir, log_path, timeout=timeout)
    attempts: list[dict[str, Any]] = []
    summary: dict[str, Any] = {
        "ok": False,
        "attempts": attempts,
        "attempt_count": 0,
        "require_revision": False,
        "final_manifest_path": None,
        "final_manifest": None,
        "elapsed_s": 0.0,
        "log_path": str(log_path),
    }

    def evaluate(version: dict[str, Any], label: str, lookup: str) -> tuple[dict[str, Any], dict[str, Any]]:
        t0 = time.perf_counter()
        payload = client.call_tool("evaluate_assembly_design", {"session_id": session_id, "assembly_spec": version})
        elapsed = time.perf_counter() - t0
        manifest = payload.get("manifest") or {}
        manifest_path = payload.get("manifest_path")
        record = {
            "attempt": payload.get("attempt", len(attempts) + 1),
            "cached": bool(payload.get("cached", False)),
            "label": label,
            "lookup": lookup,
            "elapsed_s": round(elapsed, 3),
            "manifest_path": manifest_path,
            "manifest_status": manifest.get("overall_status"),
            "passed": manifest.get("passed"),
            "failed_checks": failed_checks(manifest),
            "failed_stages": [
                stage.get("name")
                for stage in manifest.get("stages", [])
                if stage.get("status") == "failed"
            ],
            "violations": manifest.get("violations", []),
        }
        attempts.append(record)
        return payload, manifest

    try:
        client.initialize()
        tools = client.request("tools/list").get("tools", [])
        names = sorted(str(tool.get("name")) for tool in tools if isinstance(tool, dict))
        for required_tool in (
            "start_assembly_session",
            "evaluate_assembly_design",
            "get_assembly_session",
            "finalize_assembly",
        ):
            if required_tool not in names:
                raise RuntimeError(f"{required_tool} tool is missing; tools={names}")
        summary["tools"] = names

        started_session = client.call_tool(
            "start_assembly_session",
            {"max_iterations": 4},
        )
        session_id = str(started_session.get("session_id") or "")
        if not session_id or started_session.get("remaining_attempts") != 4:
            raise RuntimeError(f"start_assembly_session returned an invalid session: {started_session}")
        summary["session_id"] = session_id

        original_length = float(spec["envelope_m"]["length"])
        if original_length <= BAD_LENGTH_M:
            raise RuntimeError(
                f"spec envelope length {original_length} m is not larger than the {BAD_LENGTH_M} m failing start"
            )
        bad_spec = copy.deepcopy(spec)
        bad_spec["envelope_m"]["length"] = BAD_LENGTH_M

        _payload, bad_manifest = evaluate(bad_spec, "too-short-envelope", "bad")
        if bad_manifest.get("passed") is not False or bad_manifest.get("overall_status") != "failed":
            raise RuntimeError(
                "the intentionally too-short envelope did not fail; the gate is not discriminating"
            )
        if not has_failed_assembly_check(bad_manifest):
            raise RuntimeError("assembly_check did not fail for the too-short envelope")
        if not any(check in failed_checks(bad_manifest) for check in ("scale_match", "bounds_within_envelope")):
            raise RuntimeError(
                f"scale/bounds check did not fail; failed_checks={failed_checks(bad_manifest)}"
            )

        # Repeating the identical failed spec must return the cached failed
        # manifest with its violations and must not spend an attempt.
        failure_cache_payload, failure_cache_manifest = evaluate(
            bad_spec, "too-short-envelope-cached", "bad-cache"
        )
        if (
            failure_cache_payload.get("cached") is not True
            or failure_cache_payload.get("attempt") != 1
            or failure_cache_manifest.get("passed") is not False
            or failure_cache_manifest.get("overall_status") != "failed"
            or not failure_cache_manifest.get("violations")
        ):
            raise RuntimeError("repeated failed spec did not return the cached failed manifest")
        after_failed_cache = client.call_tool("get_assembly_session", {"session_id": session_id})
        if after_failed_cache.get("remaining_attempts") != 3:
            raise RuntimeError(
                f"failed-spec cache spent an attempt: {after_failed_cache.get('remaining_attempts')}"
            )

        repaired = copy.deepcopy(spec)
        repaired["envelope_m"]["length"] = original_length
        payload, good_manifest = evaluate(repaired, "repaired-envelope", "good")
        if good_manifest.get("passed") is not True or good_manifest.get("overall_status") != "passed":
            raise RuntimeError(
                f"repaired envelope did not pass: {good_manifest.get('violations')}"
            )
        if good_manifest.get("violations"):
            raise RuntimeError(f"passing manifest has violations: {good_manifest.get('violations')}")
        for stage_name in ("assembly_build", "assembly_check", "assembly_integrity", "assembly_draw"):
            if find_stage(good_manifest, stage_name).get("status") != "passed":
                raise RuntimeError(f"{stage_name} did not pass for the repaired envelope")
        manifest_path = payload.get("manifest_path")
        if not manifest_path or not Path(manifest_path).is_file():
            raise RuntimeError(f"manifest_path is missing on disk: {manifest_path!r}")
        qa = good_manifest.get("qa") or {}
        if qa.get("passed") is not True or any(v is not True for v in (qa.get("checks") or {}).values()):
            raise RuntimeError("passing manifest does not carry all-true QA checks")
        integrity = good_manifest.get("integrity") or {}
        if integrity.get("passed") is not True or any(v is not True for v in (integrity.get("checks") or {}).values()):
            raise RuntimeError("passing manifest does not carry all-true integrity checks")
        drawing = good_manifest.get("drawing") or {}
        if drawing.get("schema") != "loop.assembly-drawing.v1" or "NOT FOR MANUFACTURE" not in str(drawing.get("warning", "")):
            raise RuntimeError("passing manifest does not carry a valid concept drawing record")
        if len(attempts) < 2:
            raise RuntimeError("agent did not make at least two real evaluations")

        # A repeated identical spec comes from cache without spending an attempt.
        cached = client.call_tool(
            "evaluate_assembly_design",
            {"session_id": session_id, "assembly_spec": repaired},
        )
        if cached.get("cached") is not True or cached.get("manifest", {}).get("passed") is not True:
            raise RuntimeError("identical repaired spec did not hit the passing cache")
        session_record = client.call_tool("get_assembly_session", {"session_id": session_id})
        if session_record.get("remaining_attempts") != 2:
            raise RuntimeError(
                f"cache spent an attempt or session state is wrong: {session_record.get('remaining_attempts')}"
            )

        finalized = client.call_tool(
            "finalize_assembly",
            {"session_id": session_id, "assembly_spec": repaired},
        )
        if finalized.get("finalized") is not True or finalized.get("manifest", {}).get("passed") is not True:
            raise RuntimeError("finalize_assembly did not return a verified passing manifest")
        if finalized.get("manifest", {}).get("schema") != "loop.assembly-manifest.v2":
            raise RuntimeError("finalized assembly manifest has an unexpected schema")

        summary.update(
            {
                "ok": True,
                "finalized": True,
                "cached_repeat_verified": True,
                "failed_cache_verified": True,
                "final_manifest_path": manifest_path,
                "final_manifest": good_manifest,
                "final_spec": repaired,
                "note": "Bounded assembly session: failed evaluation, cached failed repeat, repaired evaluation, cached passing repeat, and hash-verified finalize through real MCP tools.",
            }
        )
    except Exception as exc:  # noqa: BLE001 - always write a truthful summary
        summary["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        summary["attempt_count"] = len(attempts)
        summary["completed_evaluations"] = sum(1 for a in attempts if not a.get("cached"))
        summary["elapsed_s"] = round(time.perf_counter() - started, 3)
        try:
            client.close()
        except Exception:  # noqa: BLE001
            pass
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", default=str(DEFAULT_SPEC))
    parser.add_argument("--sessions-dir", default=str(ROOT / ".runs/gates/g6/sessions"))
    parser.add_argument("--summary-out", default=str(ROOT / ".runs/gates/g6/mcp_loop_summary.json"))
    parser.add_argument("--require-revision", action="store_true")
    parser.add_argument("--timeout", type=float, default=420.0)
    args = parser.parse_args()

    spec = load_json(Path(args.spec))
    summary = run_agent(spec, Path(args.sessions_dir), args.timeout)
    summary["require_revision"] = bool(args.require_revision)
    if args.require_revision and summary.get("ok") and int(summary.get("completed_evaluations", 0)) < 2:
        summary["ok"] = False
        summary["error"] = "require_revision was set but fewer than two evaluations completed"
    summary_path = Path(args.summary_out)
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(
        json.dumps(
            {
                "ok": summary.get("ok"),
                "attempt_count": summary.get("attempt_count"),
                "attempt_labels": [a.get("label") for a in summary.get("attempts", [])],
                "manifest_statuses": [a.get("manifest_status") for a in summary.get("attempts", [])],
                "final_manifest_path": summary.get("final_manifest_path"),
                "summary_path": str(summary_path),
                "error": summary.get("error"),
            },
            indent=2,
        )
    )
    return 0 if summary.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
