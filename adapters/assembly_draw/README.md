# assembly_draw adapter

Builds a concept general-arrangement (GA) drawing for a multi-part assembly
from real STEP geometry. Contract: [`docs/ASSEMBLY_PHASE2.md`](../../docs/ASSEMBLY_PHASE2.md)
section 4; base assembly spec: [`docs/ASSEMBLY_CONTRACTS.md`](../../docs/ASSEMBLY_CONTRACTS.md).

This is **not** a manufacturing release. Every sheet carries
`CONCEPT - NOT FOR MANUFACTURE`. It adds measured overall reference dimensions
verified by an independent STEP re-import in a separate fresh Python process, one real longitudinal centre-plane
section view, structured reference-only datum feature symbols and feature
control frames, a deterministic concept tolerance stack-up, and a checker
approval block that always says `PENDING`. There is no full section schedule,
full GD&T definition, or human checker approval.

## Input and outputs

`request.input.assembly_spec` is required and is validated independently by a
self-contained copy of `spec_contract.py` (with optional component `parent`
support). `request.input.drawing_spec` is optional and accepts the plate-draw
keys: `title`, `drawing_number`, `revision`, `material`, `sheet_size` (`A3` or
`A4`), and `project`. Defaults: title from `designation`, drawing number from
`assembly_id`, revision `A`, project `LOOP ENGINE`, sheet `A3`.

The adapter reads `assembly.step` from `--out`. It never reads
`assembly-meta.json`, the BOM, or `geometry-qa.json`.

Artifacts (exact set):

- `assembly_drawing.svg` — valid SVG with real projected view paths, the
  centre-plane section view, dimension lines/arrows, datum feature symbols and
  feature-control callouts, tolerance table, checker block, title block, and
  BOM summary table.
- `assembly_drawing.pdf` — one-page vector PDF with extractable text; deterministic
  bytes via ReportLab invariant mode.
- `assembly_drawing.json` (`loop.assembly-drawing.v1`) — existing sheet/scale/
  extents/views/BOM/files/checks plus:
  - `dimensions`: overall `overall_length`, `overall_width`, `overall_height`;
    each has `name`, `value_m`, `value_mm`, `view`, `placement`, `text`, `unit`,
    `reference_only`, and `provenance` (`source`, `source_sha256`, `method`,
    `axis`, independent-verification flag). Values come from the measured
    imported STEP bounding box and are re-checked against a fresh import.
  - `measurement`: STEP source hash, measurement method, independent
    re-measurement rule, `remeasurement_verified`, `max_error_m`,
    `remeasured_extents_m`, and per-dimension `comparisons` with errors and
    tolerances. A mismatch fails the adapter closed with
    `dimension_mismatch`.
  - `sections`: one section record for `A-A`: plane axis and offset, view
    direction and axes, STEP section method, edge/path counts, measured
    section extents, and sheet bounds.
  - `gdt`: `reference_only`, `standard_compliance` (none - not ASME/ISO
    certified), `datum_reference_frame` (primary A, secondary B, tertiary C),
    `datums` A/B/C with planar feature type, role, material condition (RFS),
    and datum-feature-symbol description, and three `frames`: overall profile,
    datum-C flatness, and datum-B perpendicularity to A. Frames include
    `control_symbol`, tolerance zone, material condition, ordered `datums`,
    `datum_references`, and reference-only text.
  - `tolerance_stack`: `reference_only`, `method`, `assumptions`, `axes`
    (`length`/`width`/`height`) with min/max instance positions, contributor
    counts and depth-limited contributor samples, `worst_case_m`, `rss_m`,
    `limit_m`, `passed`, and a note.
  - `review`: `checker_approval: "pending"`, `required: true`, required
    `fields` (`name`, `date`, `signature`), and a note.
  - `checks` also reports `dimensions_annotated`, `dimension_remeasurement`,
    `section_views`, `section_paths`, `datum_symbols`, `gdt_frame_count`,
    `tolerance_stack_computed`, and `checker_approval_pending`.

`result.summary`: sheet size, scale, view count, visible path count, instance
count, BOM mass, dimension count, `dimension_remeasurement_verified`,
`section_views`, `section_paths`, `datum_symbols`, `gdt_frame_count`,
`tolerance_stack_passed`, `checker_approval` (always `pending`), and warning.

## Views and sheet layout

- Geometry is imported from `assembly.step` with CadQuery/OCP. Views are
  hidden-line-removal projections of the real B-rep edges, not bounding boxes:
  TOP (plan), SIDE (longitudinal elevation), and FRONT (end elevation), with
  +Z up and +Y/+X as appropriate on paper. Visible edges only; hidden edges are
  omitted for clarity. The isometric view is added when the span is at most
  12 m and all views fit at the chosen standard scale.
- The section view `SECTION A-A (LONGITUDINAL CENTRE PLANE)` is a real
  `BRepAlgoAPI_Section` intersection of the imported STEP shape with a plane
  through the bounding-box Y centre. The cut curves lie in the X-Z plane and
  are projected with +X right and +Z up. It is one section per pack, not a full
  section schedule.
- HLR uses `HLRBRep_Algo` with a curve deflection of `0.0005 * max_span`
  (model mm). The projection is sampled from `VCompound`, `OutLineVCompound`,
  and `Rg1LineVCompound`, with duplicate polylines removed.
- Scale is selected from `1:1, 1:2, 1:5, 1:10, 1:20, 1:25, 1:50, 1:100,
  1:200, 1:250, 1:500, 1:1000`. The first candidate layout/scale where all
  views plus labels and dimension margins fit above the footer wins. Five-view
  layouts use a 2x3 grid (top, side / front, isometric / section). If five views
  do not fit, the isometric is dropped and four views use top, side / front,
  section (truck and airliner packs where the isometric does not fit).
- Overall reference dimensions use the measured STEP extents: L above TOP, W
  right of TOP, H left of SIDE. Extension lines, arrowheads, and mm values are
  drawn in SVG and PDF; dimension labels are staggered vertically in the column
  gap to avoid overlap.
- The footer has three zones: a seven-row title block, a three-column BOM
  summary table, and a notes strip above them. The notes strip holds the datum
  frame/GD&T reference callouts, the tolerance stack-up table, and the pending
  checker approval block. A3 uses a 72 mm footer (22 mm notes strip); A4 uses
  60 mm (19 mm notes strip).

### Reference tolerance stack-up method

- Assumed position tolerance: **±0.5 mm per hierarchy link** (`0.5 * (depth + 1)`
  mm for a component instance, where root depth is 0). This is a concept
  assumption, not a measured capability.
- Instances are expanded from the validated spec in list order using
  `position_m + index * pattern.offset_m`. For each axis, the contributors are
  the instances at the minimum and maximum coordinate.
- Worst-case stack is the sum of the largest tolerance magnitudes at the min and
  max faces; RSS is the root-sum-square of those two magnitudes. The limit is
  **0.5% of the declared envelope** on that axis.
- The adapter reports `tolerance_stack.passed` and `summary.tolerance_stack_passed`
  but does not fail the drawing when the reference stack exceeds its limit. The
  stack is reference-only and is not a production tolerance analysis.

## Measured performance (this revision)

Fixture (1.8 x 0.62 x 1.1 m, 5 views including section and isometric) passes in
about 5 s at 1:25 with 14 section paths. A real bicycle pack build plus draw
passes in about 14 s of draw time at 1:25 with 5 views, 409 section paths, and
550 / 336 / 18 KB SVG / PDF / JSON, well below the 5 MB artifact limit. Repeated
runs with the same STEP bytes produce byte-identical SVG, PDF, and JSON files.
The larger notes strip and section view reduce the chosen scale on some sheets
versus earlier revisions; check each pack run for its selected scale and time.
The section and independent re-measurement add one STEP section boolean and one
fresh STEP import in a separate subprocess (bounded to 90 s) to the run time.
The subprocess helper (`remeasure_step.py`) checks the STEP SHA-256 before and
after measurement and returns extents, solid count, and its child PID. The
adapter fails closed unless the re-imported solid count equals the spec's
expected instance count. The
adapter fails closed on timeout, non-zero exit, malformed output, wrong hash, or
a same-process PID.

## Tests

```bash
cd adapters/assembly_draw
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_adapter.py -q
```

17 tests cover: valid A3 drawing and all artifact hashes; extractable PDF text
and SVG paths; section view geometry/metadata and rendered section label;
datum symbols and structured frames; dimension provenance and separate-process
re-measurement pass (child PID differs, hash matches, extents agree); bad
helper output, non-zero exit, missing/corrupt STEP rejected; a tampered or
missing dimension rejected with `dimension_mismatch`; view aspect ratios
derived from the real STEP extents;
dimensions/GD&T/tolerance/review fields and rendered text; tolerance stack-up
values from positions, patterns and hierarchy; a deliberately failing reference
stack reported without failing the drawing; byte-identical rebuilds with the
same STEP bytes; A4 + custom title block; missing STEP; corrupt STEP; invalid
AssemblySpec; parent-cycle rejection; bad drawing_spec; wrong
adapter/malformed request exits.

## Limits and failure behavior

- Concept GA sheet only, marked `CONCEPT - NOT FOR MANUFACTURE`. It is not a
  manufacturing drawing and has one centre-plane section only; no full section
  schedule, welding symbols, assembly instructions, full GD&T definition, or
  tolerance stack for manufacture.
- Overall L/W/H dimensions are measured STEP reference values in mm and are
  re-measured from a fresh STEP import in a separate Python subprocess; the
  helper checks the source SHA-256 and bounds runtime/output, and mismatch or
  failure closes the stage. This is an independent automation check, not a
  substitute for a dimensional inspection or drawing standard.
- Datum feature symbols, ordered datum references, and feature-control frames
  are structured REFERENCE-ONLY concept callouts. They are not ASME Y14.5 or
  ISO 1101 compliant, and they do not define inspection or acceptance
  requirements.
- Tolerance stack-up uses assumed concept tolerances (0.5 mm per hierarchy
  link) and a 0.5% envelope limit. It is not measured production capability or
  a certified tolerance analysis. The stack `passed` flag is informational.
- Checker approval is always `PENDING` and requires separate human sign-off.
  `drawing_spec` cannot set a checker name or mark approval.
- Visible edges only; hidden geometry is not drawn. Very small internal parts
  may be hidden behind shells at this deflection/scale.
- BOM summary and mass come from the validated spec and nominal material
  densities, not from weighed parts or build metadata.
- A drawing is not a substitute for a human checker or stress authority. No
  airworthiness, road-legal, or manufacturing claim is made.
- Domain failures (invalid spec, drawing spec, missing/corrupt STEP, projection
  or layout failure) write `result.json` with `status: "failed"` and exit 0 so
  the engine records a failed stage. Malformed request envelopes and missing
  engines exit 2. Outputs are removed on any failure.
