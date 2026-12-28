# CAM human review gate

Status: **human review pending; no cutting authorization issued.**

The plate CAM chain (`loop-cam` plus the Rust engine) produces a 2.5-D milling plan, G-code, and a heightmap stock-removal/collision simulation. A passing CAM stage means those deterministic simulation checks passed. It is **not** permission to cut metal.

## Machine-checkable fields

Both `jobs/cam/cam-plan.json` and `jobs/cam/stock-simulation.json` contain:

```json
"review": {
  "human_review_required": true,
  "human_review_status": "pending",
  "cut_authorized": false,
  "warning": "NOT AUTHORIZED TO CUT METAL. Simulation pass is not human approval. A qualified human machinist must review tooling, work holding, fixture, clamps, feeds, speeds, G-code, and the machine post before any cut."
}
```

The `cam` stage `details` also carries `human_review_required: true`, `human_review_status: "pending"`, `cut_authorized: false`, and a safety note.

The crate has no API to mark a plan approved, and `drawing_spec`/request input cannot set review fields. There is no self-approval path in the engine. Gate 5 (`tests/gates/run_gates.py`) fails if any review field is missing, if the status is not `pending`, if `cut_authorized` is not `false`, or if the warning is missing; it still requires stock-removal and collision checks to pass.

## What a human must check before cutting

1. Stock size, material, and actual plate revision match the plan.
2. Tooling: cutter diameter/type, flute length, holder, stick-out, and tool-change positions.
3. Work holding: vise/fixture, clamps, parallels, and probe or edge-finder setup.
4. Feeds, speeds, depth per pass, plunge rate, and safe-Z height for this machine.
5. G-code and controller post-processor dialect, start/end blocks, and machine limits.
6. First-article and in-process inspection method for the holes and outer profile.

## What automation did not do

No human machinist reviewed the CAM plans, G-code, setup, or drawings in this repository. No physical cut was made or verified. `loop-cam` does not model the tool holder, fixture, clamps, machine dynamics, coolant, chip evacuation, or a controller-specific post-processor. Gate G5 and G7 are automated simulation checks only.
