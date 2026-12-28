# Qualification gate results (G7)

Generated: 2026-12-28T20:20:45Z  
Overall: **PASS** (5/5 packs).

## Commands

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_qualification_gate.py
/tmp/loop-tools/gate0-env/bin/python tests/gates/run_qualification_gate.py --report-only
```

## Component qualification (real CLI -> full eight-stage plate loop)

| Pack | Result | Component / part | Subsystem | Stages | Artifacts | Mass (kg) | Safety factor (min) | Fine deflection mm (limit) | Mesh change defl/stress % (limit) | CAM | Time (s) |
| --- | --- | --- | --- | ---: | ---: | ---: | --- | --- | --- | --- | ---: |
| `bicycle` | pass | `frame.mounting_plate` / BIKE-PLT-001 | frame | 8 | 12 | 0.882 | 6.729 (min 2.000) | 0.1296 (1.0000) | 0.226 / 2.275 (5.000) | pass | 12.925 |
| `car` | pass | `body.mounting_plate` / CAR-PLT-001 | body | 8 | 12 | 0.882 | 6.729 (min 2.000) | 0.1296 (1.0000) | 0.226 / 2.275 (5.000) | pass | 12.877 |
| `truck` | pass | `chassis.mounting_plate` / TRK-PLT-001 | chassis | 8 | 12 | 0.882 | 6.729 (min 2.000) | 0.1296 (1.0000) | 0.226 / 2.275 (5.000) | pass | 12.146 |
| `boeing_757_200` | pass | `cabin.mounting_plate` / B752-PLT-001 | cabin | 8 | 12 | 0.882 | 6.729 (min 2.000) | 0.1296 (1.0000) | 0.226 / 2.275 (5.000) | pass | 12.222 |
| `airbus_a380_800` | pass | `cabin.mounting_plate` / A388-PLT-001 | cabin | 8 | 12 | 0.882 | 6.729 (min 2.000) | 0.1296 (1.0000) | 0.226 / 2.275 (5.000) | pass | 12.549 |

## Criteria

- **G7.1**: Each of the five packs exposes exactly one steel_1018_nominal mounting_plate component with the contract parameters and count 1.
- **G7.2**: qualify-component exits 0 with a passed loop.manifest.v1; the eight plate stages run in order and pass; exactly 12 artifacts exist and every hash verifies.
- **G7.3**: Independent geometry QA reports schema loop.geometry-qa.v1, passed=true, and all seven QA checks true; the manifest design is the exact mounting_plate design spec.
- **G7.4**: FEA and constraints pass: safety factor >= min_safety_factor, fine-mesh deflection <= max_deflection_m, reaction balance passes, and mesh convergence change is <= max_mesh_change_pct for deflection and stress.
- **G7.5**: Drawing and CAM stages pass; CAM checks include collision_free, stock_removal_simulation, holes_cleared, rapid_clearance, and finite coordinates; stock-simulation.json reports passed; metrics.cam_passed is true.

## Limits and honest notes

- Component qualification screens one plate bracket per pack under the generic plate load case (500 N tip load, nominal steel 1018 screening values). It is not a vehicle load-case analysis.
- Passing FEA, convergence, and constraints here does not qualify the full vehicle, the bracket's installed boundary conditions, fasteners, fatigue, buckling, or crash behavior.
- CAM output is not safe to cut until stock-removal and collision checks pass and a human reviews tooling, work holding, feeds, speeds, and the machine post. No human review is implied by this gate.
- The 12 artifacts are hashed and checked locally; the drawing and CAM apply to the selected plate component only.
- No pass/fail decision is made by an LLM; every gate is deterministic code.
