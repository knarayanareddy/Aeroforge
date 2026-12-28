# Loop engine contracts (v1)

This file is the source of truth for the single-part plate loop, the Rust control layer, and every plate adapter. If a change is needed, tell the lead so all sides stay aligned. The multi-part vehicle layer has its own contract: [`ASSEMBLY_CONTRACTS.md`](ASSEMBLY_CONTRACTS.md).

## Units and material

- Public JSON contracts use SI: metres, newtons, pascals, kilograms, seconds.
- STEP files are written in millimetres. All adapters convert at their edge.
- The only material in v1 is `steel_1018_nominal`:
  - elastic modulus `205_000_000_000` Pa
  - Poisson ratio `0.29`
  - yield strength `370_000_000` Pa
  - density `7850` kg/m^3
- These are nominal screening values, not design allowables.

## Part family: `mounting_plate`

A rectangular plate with bounds `x in [0, L]`, `y in [0, W]`, `z in [0, T]` in mm. All four vertical corner edges have radius `R`. Four vertical through holes have diameter `D`, with centers at `(E,E)`, `(L-E,E)`, `(L-E,W-E)`, `(E,W-E)`.

`DesignSpec`:

```json
{
  "schema": "loop.design-spec.v1",
  "family": "mounting_plate",
  "material_id": "steel_1018_nominal",
  "parameters": {
    "length_m": 0.12,
    "width_m": 0.08,
    "thickness_m": 0.006,
    "corner_radius_m": 0.004,
    "hole_diameter_m": 0.008,
    "hole_inset_m": 0.012,
    "hole_count": 4
  }
}
```

Validation rules in v1:

- all parameter values are finite numbers; `hole_count` is exactly `4`;
- `L > 0`, `W > 0`, `T > 0`, `D > 0`;
- `0 <= R <= min(L, W) / 2`;
- `E > D/2`; `L - 2E > D`; `W - 2E > D`; `E - D/2 > 0`;
- minimum wall `1 mm`: `E - D/2 >= 0.001`, `L - 2E - D >= 0.001`, `W - 2E - D >= 0.001`;
- hole and fillet clearance: `E - D/2 - R >= 0.001`;
- material id must be `steel_1018_nominal`.

## Analysis and limits

`AnalysisSpec`:

```json
{
  "schema": "loop.analysis-spec.v1",
  "load_case": "tip_load",
  "description": "Clamp the x=0 short face. Apply the force at the centre of the x=L short end.",
  "fixed_face": "x_min",
  "force_vector_n": [0.0, 0.0, -500.0],
  "mesh_levels": ["coarse", "fine"]
}
```

`Constraints`:

```json
{
  "schema": "loop.constraints.v1",
  "min_safety_factor": 2.0,
  "max_deflection_m": 0.001,
  "max_mass_kg": null,
  "max_mesh_change_pct": 5.0,
  "max_iterations": 6
}
```

`max_mass_kg` may be `null`. Safety factor is `yield_strength_pa / max_von_mises_pa`. Mesh change is the percent change between coarse and fine for both maximum deflection and maximum von Mises stress: `abs(fine - coarse) / max(abs(fine), 1e-12) * 100`.

## Adapter process protocol

Each adapter is called as:

```bash
<adapter command> --request <request.json> --out <job_dir>
```

Inside `<job_dir>` the adapter writes `result.json` and its artifacts. Artifact paths in `result.json` are relative to `<job_dir>`.

`request.json`:

```json
{
  "schema": "loop.adapter-request.v1",
  "request_id": "uuid",
  "adapter": "cad_build",
  "input": {
    "design_spec": { "...": "DesignSpec" },
    "analysis_spec": { "...": "AnalysisSpec (optional for some adapters)" },
    "constraints": { "...": "Constraints (optional for some adapters)" },
    "mesh_level": "coarse",
    "drawing_spec": { "...": "optional" }
  }
}
```

`result.json`:

```json
{
  "schema": "loop.adapter-result.v1",
  "request_id": "same uuid",
  "adapter": "cad_build",
  "status": "passed",
  "engine": { "name": "cadquery", "version": "2.8.0" },
  "summary": { "...": "adapter-specific small summary" },
  "artifacts": [
    { "path": "model.step", "media_type": "model/step", "bytes": 1234, "sha256": "hex" }
  ],
  "error": null
}
```

On failure, set `"status":"failed"` and `"error":{"code":"...","message":"..."}`. Keep `artifacts` to files that exist. Do not list `result.json` itself.

Every adapter must:

- reject wrong schema/version or missing required inputs;
- pin and report its engine name/version;
- write deterministic files;
- fail closed on any internal error;
- never use the network;
- use only files inside `--out` (plus its own program files).

## Stage contracts

### 1. `cad_build`

Input: `design_spec`.
Output artifacts: `model.step`, `build-meta.json`.
`result.summary`: `bounds_mm`, `volume_m3`, `mass_kg`, `hole_count`, `corner_radius_m`.

### 2. `cad_check`

Reads `model.step` from `--out`. Input: `design_spec`.
Output artifact: `geometry-qa.json` (schema `loop.geometry-qa.v1`).

```json
{
  "schema": "loop.geometry-qa.v1",
  "passed": true,
  "checks": {
    "valid_solid": true,
    "single_solid": true,
    "bounds_match": true,
    "volume_match": true,
    "mass_match": true,
    "holes_match": true,
    "fillets_match": true
  },
  "expected": { "bounds_mm": {}, "volume_m3": 0.0, "mass_kg": 0.0, "hole_count": 4, "hole_diameter_m": 0.0, "corner_radius_m": 0.0 },
  "measured": { "bounds_mm": {}, "volume_m3": 0.0, "mass_kg": 0.0, "surface_area_m2": 0.0, "hole_count": 4, "hole_diameters_m": [], "hole_centers_mm": [], "corner_fillet_count": 4 },
  "errors": []
}
```

`bounds_mm`: `{"x":[min,max],"y":[min,max],"z":[min,max]}`. All adapters must use this same shape when bounds are reported.

`cad_check` must independently re-import `model.step`, not trust `build-meta.json`. It must list only `geometry-qa.json` in its artifacts.

### 3. `fea_solve`

Reads `model.step` and `geometry-qa.json` from `--out`; require QA `passed == true`. Input: `design_spec`, `analysis_spec`, `mesh_level` (`"coarse"` or `"fine"`).
Output artifacts: `fea-result.json` (schema `loop.fea-result.v1`), plus optional raw solver files under 5 MB (for example `fea-mesh.msh`, `fea.dat`). Do not keep huge `.frd` files.

```json
{
  "schema": "loop.fea-result.v1",
  "solver": "calculix",
  "solver_version": "2.24",
  "mesh_level": "coarse",
  "status": "solved",
  "converged": true,
  "max_von_mises_pa": 0.0,
  "max_deflection_m": 0.0,
  "safety_factor": 0.0,
  "applied_force_n": 500.0,
  "reaction_force_n": 500.0,
  "reaction_balance_error_pct": 0.0,
  "mesh": { "nodes": 0, "elements": 0, "element_type": "C3D10", "target_size_mm": 0.0 },
  "warnings": []
}
```

`result.summary` contains the key metrics. `result.status` is `"passed"` when the solver ran and the result is valid; the Rust control layer decides whether constraints pass. `status` in `fea-result.json` is `"solved"` or `"failed"`.

### 4. `draw`

Reads `model.step` and `geometry-qa.json`. Input: `design_spec`, optional `drawing_spec`.
Output artifacts: `drawing.svg`, `drawing.dxf`, `drawing.pdf`, `drawing.json`.
`drawing.dxf` must be R2000+ valid DXF with native `DIMENSION` entities for overall length, width, thickness, hole diameter/quantity, and a title block text. `drawing.pdf` must be one-page vector output with readable title. `drawing.json` records sheet size, title block, dimension values, and files.

### 5. CAM (`loop-cam` Rust crate)

CAM is implemented in Rust, not as a Python adapter. The engine converts SI to mm and calls the crate directly.
Input plate bounds in mm: `x in [0,L]`, `y in [0,W]`, `z in [0,T]`. For machining, stock top is `Z=0`, stock bottom is `Z=-T`, and the finished plate occupies `Z in [-T,0]`.
Required outputs: `part.gcode`, `cam-plan.json`, `stock-simulation.json`.
Required checks: finite coordinates; tool reach/clearance; cutting moves inside stock; no collision with the finished plate except inside the four intended holes; through holes fully cleared; outside stock fully cleared; G-code has start/end markers and matches plan; simulation report says `passed: true` only if all checks pass.
Required human-review fields in both `cam-plan.json` and `stock-simulation.json`: `review.human_review_required: true`, `review.human_review_status: "pending"`, `review.cut_authorized: false`, and a warning containing `NOT AUTHORIZED TO CUT METAL`. A passing CAM stage means the simulation checks passed; it does **not** authorize cutting metal. Only a qualified human machinist can approve the setup, tooling, feeds, speeds, G-code, and machine post. See [`CAM_HUMAN_REVIEW.md`](CAM_HUMAN_REVIEW.md).

## Engine gate order

`cad_build` -> `cad_check` -> `fea_solve` coarse -> `fea_solve` fine -> mesh convergence -> constraints -> `draw` -> CAM -> manifest.

A run passes only if every stage is enabled and passes. CLI flags may skip stages for focused tests, but the manifest records each skipped stage as `"skipped"` and the overall result is `"incomplete"`, not `"passed"`. MCP `evaluate_design` always runs the full chain.
