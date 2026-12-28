# loop-cam

Deterministic 2.5-D CAM planning and stock-removal simulation for the `mounting_plate` family in the loop engine.

> **Not safe to cut without review.** This crate checks the finished plate, stock clearance, and a heightmap stock-removal model. It does not model the tool holder, fixture, clamps, machine dynamics, or a controller-specific post-processor. Verify the setup and post before cutting metal.
>
> **No cutting authorization is issued by the engine.** Every `cam-plan.json` and `stock-simulation.json` carries a `review` object with `human_review_required: true`, `human_review_status: "pending"`, and `cut_authorized: false`. A passing simulation is a safety screen, never permission to cut. Human machinist review remains pending until a qualified person signs off outside the engine.

## Scope

The plate has bounds `x in [0, L]`, `y in [0, W]`, `z in [0, T]` in CAD coordinates (millimetres). It has four vertical corner fillets of radius `R` and four through holes of diameter `D` at `(E,E)`, `(L-E,E)`, `(L-E,W-E)`, and `(E,W-E)`.

For machining:

- stock top is `Z = 0`;
- stock bottom is `Z = -T`;
- finished plate occupies `Z in [-T, 0]`;
- stock footprint is the plate rounded rectangle offset outward by `stock_margin_mm`, with corner radius `R + stock_margin_mm`;
- `stock_margin_mm` must be positive and no larger than the profile tool radius, so the profile tool reaches the stock edge.

## Public API

The stub contract is unchanged:

- `PlateDimensions`
- `CamSettings` and `CamSettings::default()`
- `CamArtifacts`
- `CamError`
- `plan_plate_cam(plate, settings) -> Result<CamArtifacts, CamError>`

Added public API:

- `BoundsMm`
- `SimulationChecks`
- `SimulationReport`
- `CamReview` (human-review state; always pending, never authorized)
- `simulate_gcode(plate, settings, gcode) -> Result<SimulationReport, CamError>`
- constants `CAM_PLAN_SCHEMA`, `STOCK_SIMULATION_SCHEMA`, and `CAM_GENERATOR_VERSION`

`plan_plate_cam` returns `Err(CamError::InvalidInput(..))` on invalid input. It returns `Ok(CamArtifacts { passed: false, .. })` when the input is valid but a generated plan fails a safety check, so the caller can record the plan and its violations. `simulate_gcode` returns `Err(CamError::Simulation(..))` for malformed or unsupported G-code, and `Ok(SimulationReport { passed: false, .. })` for valid G-code that cuts the part or leaves stock/holes uncut.

Typical engine use:

1. Convert SI fields to millimetres in `PlateDimensions`.
2. Call `plan_plate_cam`.
3. Write `part.gcode`, `cam-plan.json` (from `artifacts.plan`), and `stock-simulation.json` (from `artifacts.simulation`).
4. Require `artifacts.passed == true` before marking the CAM stage passed.
5. Keep `review.human_review_status == "pending"` and `review.cut_authorized == false`; a passing CAM stage does not authorize cutting metal.

## Human review fields

`cam-plan.json` and `stock-simulation.json` both contain:

```json
"review": {
  "human_review_required": true,
  "human_review_status": "pending",
  "cut_authorized": false,
  "warning": "NOT AUTHORIZED TO CUT METAL. Simulation pass is not human approval. A qualified human machinist must review tooling, work holding, fixture, clamps, feeds, speeds, G-code, and the machine post before any cut."
}
```

The engine never writes `"approved"` or `cut_authorized: true`. Gate 5 asserts these fields are present and pending. Automation did not perform human review. See [`docs/CAM_HUMAN_REVIEW.md`](../../docs/CAM_HUMAN_REVIEW.md).

## Planned operations and G-code

Two operations, two tools:

| Tool | Type | Operation |
| --- | --- | --- |
| `T2` | through-hole drill, diameter `D` | Drill four holes to `-(T + 0.5)` mm at the four hole centres |
| `T1` | end mill, diameter `profile_tool_diameter_mm` | Profile the outer rounded rectangle to `-(T + 0.5)` mm in passes no deeper than `max_depth_per_pass_mm` |

The profile tool-centre path is offset outward by the tool radius from the plate outline. Corner arcs use radius `R + tool_radius` and 32 line segments per quarter circle. The generated G-code uses:

- `G21` (millimetres), `G90` (absolute), `G94` (feed per minute), `G17` (XY plane);
- `G0` rapids and `G1` cutting moves only;
- `T1 M6` / `T2 M6`, `S... M3`, `M5`, `M30`, and start/end `%`;
- rapids with XY motion at or above `safe_z_mm`;
- stock top `Z = 0`, with through depth `T + 0.5` mm.

No canned cycles, pecking, cutter compensation, or arcs are emitted. The profile path is already compensated by the tool radius.

## Stock-removal simulation

`simulate_gcode` parses the G-code and runs a heightmap simulation of the stock before accepting the plan:

- grid spacing is `simulation_grid_mm` (default 1 mm; allowed 0.25 to 5 mm);
- cell centres inside the stock rounded rectangle start with their top at `Z = 0`;
- cutting moves (`G1`, `G2`, `G3`) are sampled at most every half grid cell;
- at each sample, stock cells inside the active tool disk are removed down to the tool tip `Z` value (`remaining_top = min(current_top, tool_z)`);
- active tool radius comes from the `T` word: `T1` is the profile tool, `T2` is the drill (`drill_diameter_mm` or the hole diameter by default).

Cell classes use a 0.05 mm boundary tolerance to avoid classifying tangent points as removed or intact:

- **hole cells**: inside a hole disk of radius `D/2 - 0.05` mm;
- **target-solid cells**: inside the plate rounded rectangle inset by 0.05 mm and at least `D/2 + 0.05` mm from every hole centre;
- **extra-stock cells**: inside the stock footprint inset by 0.05 mm and outside the plate expanded by 0.05 mm.

Pass conditions:

- no target-solid cell has its top cut more than 0.1 mm below `Z = 0` (`collision_free`);
- every hole cell is removed to at least `Z = -T` (within 0.1 mm; `holes_cleared`);
- every extra-stock cell is removed to at least `Z = -T` (within 0.1 mm; `stock_cleared`);
- cutting moves stay within the allowed stock area (`cutting_moves_within_stock`);
- rapids with XY motion start and end at or above `safe_z_mm` (`rapid_clearance`);
- G-code has start/end `%`, `M30`/`M2`, finite coordinates, and a modal feed for cutting moves;
- `plan_plate_cam` also requires two tool changes and a positive cutting length (`gcode_matches_plan`).

A 0.01 mm tolerance is added to the stock-boundary test so 3-decimal G-code coordinates do not fail a tangent rounded corner.

### G-code subset accepted by the parser

- `G0`, `G1`, `G2`, `G3` (arcs use `I`/`J` centre offsets; `G2` is clockwise, `G3` counter-clockwise);
- `G17`, `G21`, `G40`, `G49`, `G54`, `G80`, `G90`, `G94` as accepted modal/no-op words;
- `F`, `S`, `T1`, `T2`;
- `M0`, `M1`, `M2`, `M3`, `M5`, `M6`, `M7`, `M8`, `M9`, `M30`;
- comments in parentheses or after `;`.

Unsupported G-codes, unknown words, `G20` inch mode, arc `R` format, and `K` words return an error. Missing modal feed on a cutting move is reported as a `gcode_syntax` failure; the move is still simulated so collisions are reported. Spindle state is recorded for syntax compatibility but is not a pass/fail gate in this crate.

## Tests

Run with Rust at `$HOME/.cargo/bin`:

```bash
cargo test -p loop-cam -- --nocapture
cargo check -p loop-cam
```

Last local result: **9 passed, 0 failed**, plus 0 doc-tests. In a debug build:

- `plate-01-standard` plan + simulation: about **23 ms**;
- `plate-02-thin`: about **10 ms**;
- `plate-08-large`: about **67 ms**;
- zero-fillet plate: about **10 ms**.

Test coverage:

- good plans pass for plate-01, plate-02, plate-08, and a zero-fillet plate;
- deterministic output across repeated runs;
- smaller stock margins still clear when the tool reaches the edge;
- invalid inputs rejected (bad hole count, NaN, mismatched drill diameter, stock margin too large or zero, bad grid, infinite feed, zero/oversized profile tool, unsafe safe-Z, zero stepdown);
- an injected ramp from `Z = -T` to `Z = 0` through the plate fails `collision_free` with `overcut_cells > 0`;
- an unsafe ramp without spindle or feed words still reports a collision, plus a `gcode_syntax` failure;
- a rapid XY move below safe Z fails `rapid_clearance`;
- malformed G-code and missing start/end markers fail closed;
- a `G3` arc with `I`/`J` is parsed and sampled.

## Limits

- 2.5-D plate family only: four holes and one outer profile. No pockets, slots, bosses, tabs, or 3-D surfaces.
- No tool-holder, shank, fixture, clamp, or machine-envelope collision model.
- No cutting-force, chatter, tool-wear, deflection, or thermal model.
- No controller-specific post-processor; output is generic G-code with a clear warning.
- Generated G-code uses line segments for arcs and has no peck cycle or chip breaking.
- The simulation grid is a heightmap. It cannot represent undercuts or full 3-D tool geometry.
- Passing this crate is a software safety screen, not machine certification or proof that a part is manufacturable.

## Reuse and attribution

This crate is original Rust code written for the loop engine. It does not copy code from AeroForge or any external CAM project. Gate 0 and the review materials in this repository were used only to choose the plate family and safety checks.
