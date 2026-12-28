#!/usr/bin/env python3
"""Rule-based agent that closes the CAD -> QA -> FEA -> revision loop over MCP.

It starts the real Rust `loop-engine mcp` server, creates a session, evaluates a
mounting plate, reads the deterministic violations, revises the thickness, and
finalizes only after a passing full-chain manifest exists.

This is not an LLM. It is a deterministic client used to prove the agent-facing
MCP loop and Gate 4. The same client is imported by ten_plate_e2e.py.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import select
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
BINARY = ROOT / "target" / "release" / "loop-engine"
PYTHON = "/tmp/loop-tools/gate0-env/bin/python"
PYTHON_LIB = "/tmp/loop-tools/gate0-env/lib"


class McpError(RuntimeError):
    pass


class McpClient:
    """Minimal newline-delimited JSON-RPC 2.0 client for loop-engine mcp."""

    def __init__(self, sessions_dir: Path, log_path: Path, timeout: float = 420.0) -> None:
        self.timeout = timeout
        self._next_id = 0
        self._stderr = open(log_path, "w", encoding="utf-8")
        env = dict(os.environ)
        env.setdefault("LOOP_ADAPTER_ROOT", str(ROOT / "adapters"))
        env.setdefault("LOOP_PYTHON", PYTHON)
        env.setdefault("LOOP_PYTHON_LIB", PYTHON_LIB)
        sessions_dir.mkdir(parents=True, exist_ok=True)
        self.proc = subprocess.Popen(
            [str(BINARY), "mcp", "--sessions-dir", str(sessions_dir)],
            cwd=str(ROOT),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=self._stderr,
            text=True,
            bufsize=1,
            env=env,
        )
        assert self.proc.stdin is not None and self.proc.stdout is not None

    def _send(self, message: dict[str, Any]) -> None:
        assert self.proc.stdin is not None
        self.proc.stdin.write(json.dumps(message, separators=(",", ":")) + "\n")
        self.proc.stdin.flush()

    def notify(self, method: str, params: dict[str, Any] | None = None) -> None:
        message: dict[str, Any] = {"jsonrpc": "2.0", "method": method}
        if params is not None:
            message["params"] = params
        self._send(message)

    def request(self, method: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
        self._next_id += 1
        req_id = self._next_id
        message: dict[str, Any] = {"jsonrpc": "2.0", "id": req_id, "method": method}
        if params is not None:
            message["params"] = params
        self._send(message)
        assert self.proc.stdout is not None
        deadline = time.monotonic() + self.timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise McpError(f"MCP response timeout for {method}")
            ready, _, _ = select.select([self.proc.stdout], [], [], remaining)
            if not ready:
                raise McpError(f"MCP response timeout for {method}")
            line = self.proc.stdout.readline()
            if not line:
                raise McpError(f"MCP server closed stdout while waiting for {method}")
            line = line.strip()
            if not line:
                continue
            try:
                response = json.loads(line)
            except json.JSONDecodeError as exc:
                raise McpError(f"non-JSON MCP output: {line[:200]!r}") from exc
            if response.get("id") != req_id:
                continue
            if "error" in response:
                raise McpError(f"MCP error for {method}: {response['error']}")
            return response.get("result", {})

    def initialize(self) -> dict[str, Any]:
        result = self.request(
            "initialize",
            {
                "protocolVersion": "2025-03-26",
                "capabilities": {},
                "clientInfo": {"name": "loop-closed-loop-agent", "version": "0.1.0"},
            },
        )
        self.notify("notifications/initialized")
        return result

    def call_tool(self, name: str, arguments: dict[str, Any]) -> dict[str, Any]:
        result = self.request("tools/call", {"name": name, "arguments": arguments})
        content = result.get("content") or []
        payload: Any = None
        if content and isinstance(content[0], dict) and "text" in content[0]:
            text = content[0]["text"]
            try:
                payload = json.loads(text)
            except json.JSONDecodeError:
                payload = {"text": text}
        if result.get("isError"):
            detail = payload.get("error") if isinstance(payload, dict) else payload
            raise McpError(f"tool {name} failed: {detail}")
        if not isinstance(payload, dict):
            raise McpError(f"tool {name} returned unexpected payload: {payload!r}")
        return payload

    def close(self) -> None:
        try:
            if self.proc.stdin:
                self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self._stderr.close()


def load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as handle:
        value = json.load(handle)
    if not isinstance(value, dict):
        raise ValueError(f"{path} must contain a JSON object")
    return value


def revised_thickness_m(spec: dict[str, Any], constraints: dict[str, Any], manifest: dict[str, Any]) -> float:
    """Estimate the next thickness from the real FEA metrics.

    Scaling estimates for a plate in bending: safety factor grows about with
    t^2 and tip deflection falls about with t^3. Add margin, then round up to
    the next 0.5 mm so CAD is clean and deterministic.
    """
    params = spec["parameters"]
    thickness = float(params["thickness_m"])
    metrics = manifest.get("metrics") or {}

    factors = [1.25]
    safety = metrics.get("safety_factor")
    if isinstance(safety, (int, float)) and safety > 0:
        factors.append(math.sqrt(float(constraints["min_safety_factor"]) / float(safety)))
    deflection = metrics.get("max_deflection_fine_m")
    if not isinstance(deflection, (int, float)):
        deflection = metrics.get("max_deflection_coarse_m")
    if isinstance(deflection, (int, float)) and deflection > 0:
        factors.append((float(deflection) / float(constraints["max_deflection_m"])) ** (1.0 / 3.0))

    target_m = thickness * max(factors) * 1.06
    target_m = max(target_m, thickness + 0.0005)
    rounded_m = math.ceil(target_m * 1000.0 / 0.5) * 0.5 / 1000.0
    if rounded_m <= thickness:
        rounded_m = round(thickness + 0.0005, 6)
    return round(rounded_m, 6)


def failed_stage_names(manifest: dict[str, Any]) -> list[str]:
    return [str(s.get("name")) for s in manifest.get("stages", []) if s.get("status") == "failed"]


def run_session(
    initial_spec: dict[str, Any],
    constraints: dict[str, Any],
    analysis: dict[str, Any],
    sessions_dir: Path,
    *,
    require_revision: bool = False,
    finalize: bool = True,
    timeout: float = 420.0,
) -> dict[str, Any]:
    """Run one real MCP session. Returns a JSON-serializable summary."""
    sessions_dir.mkdir(parents=True, exist_ok=True)
    log_path = sessions_dir / f"mcp-{os.getpid()}-{time.time_ns()}.log"
    client = McpClient(sessions_dir, log_path, timeout=timeout)
    started = time.perf_counter()
    attempts: list[dict[str, Any]] = []
    session_id: str | None = None
    spec = json.loads(json.dumps(initial_spec))
    try:
        init = client.initialize()
        if "capabilities" not in init or "tools" not in init.get("capabilities", {}):
            raise McpError(f"unexpected initialize result: {init}")
        tools = client.request("tools/list").get("tools", [])
        tool_names = sorted(t.get("name") for t in tools if isinstance(t, dict))
        expected_tools = {"evaluate_design", "finalize_design", "get_session", "start_session"}
        if not expected_tools.issubset(set(tool_names)):
            raise McpError(f"missing required MCP tools: {sorted(expected_tools - set(tool_names))}")

        session = client.call_tool(
            "start_session", {"constraints": constraints, "analysis_spec": analysis}
        )
        session_id = str(session["session_id"])
        budget = int(constraints["max_iterations"])
        completed = 0
        solver_retries = 0
        max_solver_retries = 2

        while completed < budget:
            t0 = time.perf_counter()
            try:
                payload = client.call_tool(
                    "evaluate_design", {"session_id": session_id, "design_spec": spec}
                )
            except McpError as exc:
                # A solver crash does not spend a session attempt. Nudge the
                # thickness so Gmsh produces a different mesh, then retry.
                if "evaluation_failed" not in str(exc) or solver_retries >= max_solver_retries:
                    raise
                solver_retries += 1
                old_t = float(spec["parameters"]["thickness_m"])
                delta = 0.0005 if solver_retries == 1 else -0.001
                new_t = round(max(0.001, old_t + delta), 6)
                print(
                    f"[loop] solver technical failure at {old_t * 1000:.2f} mm; "
                    f"mesh-robustness retry {solver_retries}: next thickness {new_t * 1000:.2f} mm",
                    file=sys.stderr,
                )
                attempts.append(
                    {
                        "attempt": f"technical-retry-{solver_retries}",
                        "spec_thickness_m": old_t,
                        "status": "technical_error",
                        "passed": False,
                        "elapsed_s": round(time.perf_counter() - t0, 3),
                        "violations": [str(exc)],
                        "failed_stages": ["fea_solve_technical"],
                        "metrics": {},
                        "manifest_path": None,
                    }
                )
                spec = json.loads(json.dumps(spec))
                spec["parameters"]["thickness_m"] = new_t
                continue
            elapsed = time.perf_counter() - t0
            completed += 1
            manifest = payload.get("manifest") or {}
            status = str(manifest.get("overall_status", "unknown"))
            passed = bool(manifest.get("passed", False))
            record = {
                "attempt": int(payload.get("attempt", completed)),
                "spec_thickness_m": spec["parameters"]["thickness_m"],
                "status": status,
                "passed": passed,
                "elapsed_s": round(elapsed, 3),
                "violations": manifest.get("violations", []),
                "failed_stages": failed_stage_names(manifest),
                "metrics": {
                    key: manifest.get("metrics", {}).get(key)
                    for key in (
                        "safety_factor",
                        "max_von_mises_pa",
                        "max_deflection_fine_m",
                        "mass_kg",
                        "mesh_change_stress_pct",
                        "mesh_change_deflection_pct",
                        "cam_passed",
                    )
                },
                "manifest_path": payload.get("manifest_path"),
            }
            attempts.append(record)
            if passed:
                got = client.call_tool("get_session", {"session_id": session_id})
                if not got.get("history"):
                    raise McpError("get_session returned no history after passing evaluation")
                final: dict[str, Any] = {
                    "ok": True,
                    "session_id": session_id,
                    "attempts": attempts,
                    "attempt_count": len(attempts),
                    "completed_evaluations": completed,
                    "final_design": spec,
                    "final_manifest_path": payload.get("manifest_path"),
                    "final_manifest": manifest,
                    "finalized": False,
                    "require_revision": require_revision,
                    "elapsed_s": round(time.perf_counter() - started, 3),
                }
                if require_revision and completed < 2:
                    final["ok"] = False
                    final["error"] = "initial design passed but this gate requires a revision (attempt >= 2)"
                    return final
                if finalize:
                    fin = client.call_tool(
                        "finalize_design", {"session_id": session_id, "design_spec": spec}
                    )
                    if fin.get("finalized") is not True:
                        raise McpError(f"finalize_design did not finalize: {fin}")
                    fin_manifest = fin.get("manifest") or {}
                    if not fin_manifest.get("passed") or fin_manifest.get("overall_status") != "passed":
                        raise McpError("finalized manifest is not passing")
                    final["finalized"] = True
                    final["final_manifest_path"] = fin.get("manifest_path", final["final_manifest_path"])
                return final

            # Failed evaluation: only constraints/convergence failures are revised.
            # A technical-looking failure in an earlier stage stops the session.
            if not manifest.get("stages"):
                raise McpError(f"failed evaluation returned no stages: {payload}")
            metrics = manifest.get("metrics") or {}
            can_revise = all(
                stage.get("status") != "failed"
                for stage in manifest.get("stages", [])
                if stage.get("name") in ("cad_build", "cad_check", "fea_coarse", "fea_fine", "draw")
            )
            if not can_revise:
                return {
                    "ok": False,
                    "session_id": session_id,
                    "attempts": attempts,
                    "attempt_count": len(attempts),
                    "error": "non-revisable stage failed (CAD, FEA solver, or drawing); not finalizing",
                    "final_design": spec,
                    "finalized": False,
                    "elapsed_s": round(time.perf_counter() - started, 3),
                }
            new_t = revised_thickness_m(spec, constraints, manifest)
            if new_t <= float(spec["parameters"]["thickness_m"]):
                return {
                    "ok": False,
                    "session_id": session_id,
                    "attempts": attempts,
                    "attempt_count": len(attempts),
                    "error": "revision did not change the design",
                    "final_design": spec,
                    "finalized": False,
                    "elapsed_s": round(time.perf_counter() - started, 3),
                }
            spec = json.loads(json.dumps(spec))
            spec["parameters"]["thickness_m"] = new_t
            print(
                f"[loop] attempt {record['attempt']} failed; next thickness {new_t * 1000:.2f} mm; "
                f"violations={len(record['violations'])}",
                file=sys.stderr,
            )

        return {
            "ok": False,
            "session_id": session_id,
            "attempts": attempts,
            "attempt_count": len(attempts),
            "error": "iteration budget exhausted without a passing design",
            "final_design": spec,
            "finalized": False,
            "elapsed_s": round(time.perf_counter() - started, 3),
        }
    finally:
        client.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", default=str(ROOT / "schemas/examples/design-spec.json"))
    parser.add_argument("--analysis", default=str(ROOT / "schemas/examples/analysis-spec.json"))
    parser.add_argument("--constraints", default=str(ROOT / "schemas/examples/constraints.json"))
    parser.add_argument("--sessions-dir", default=str(ROOT / ".runs/gates/g4/sessions"))
    parser.add_argument("--summary-out", default=str(ROOT / ".runs/gates/g4/summary.json"))
    parser.add_argument("--final-design-out", default=str(ROOT / ".runs/gates/g4/final-design.json"))
    parser.add_argument("--require-revision", action="store_true")
    parser.add_argument("--no-finalize", action="store_true")
    parser.add_argument("--timeout", type=float, default=420.0)
    args = parser.parse_args()

    spec = load_json(Path(args.spec))
    analysis = load_json(Path(args.analysis))
    constraints = load_json(Path(args.constraints))
    result = run_session(
        spec,
        constraints,
        analysis,
        Path(args.sessions_dir),
        require_revision=args.require_revision,
        finalize=not args.no_finalize,
        timeout=args.timeout,
    )
    summary_path = Path(args.summary_out)
    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    if result.get("ok"):
        Path(args.final_design_out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.final_design_out).write_text(
            json.dumps(result["final_design"], indent=2) + "\n", encoding="utf-8"
        )
    print(
        json.dumps(
            {
                "ok": result.get("ok"),
                "session_id": result.get("session_id"),
                "attempt_count": result.get("attempt_count"),
                "finalized": result.get("finalized"),
                "attempts": [
                    {
                        "attempt": a["attempt"],
                        "thickness_mm": round(a["spec_thickness_m"] * 1000.0, 3),
                        "status": a["status"],
                        "elapsed_s": a["elapsed_s"],
                    }
                    for a in result.get("attempts", [])
                ],
                "summary_path": str(summary_path),
                "error": result.get("error"),
            },
            indent=2,
        )
    )
    return 0 if result.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
