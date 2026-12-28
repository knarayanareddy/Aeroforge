# assembly_draw adapter

Builds a concept general-arrangement (GA) drawing for a multi-part assembly
from real STEP geometry. Contract: [`docs/ASSEMBLY_PHASE2.md`](../../docs/ASSEMBLY_PHASE2.md)
section 4; base assembly spec: [`docs/ASSEMBLY_CONTRACTS.md`](../../docs/ASSEMBLY_CONTRACTS.md).

This is **not** a manufacturing release. Every sheet carries
`CONCEPT - NOT FOR MANUFACTURE`. It adds measured overall reference dimensions,
reference-only datum/GD&T callouts, a deterministic concept tolerance stack-up,
and a checker approval block that always says `PENDING`. There is no section
views, full GD&T definition, or human checker approval.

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

- `assembly_drawing.svg` — valid SVG with real projected view paths, dimension
  lines/arrows, datum and feature-control callout, tolerance table, checker
  block, title block, and BOM summary table.
- `assembly_drawing.pdf` — one-page vector PDF with extractable text; deterministic
  bytes via ReportLab invariant mode.
- `assembly_drawing.json` (`loop.assembly-drawing.v1`) — existing sheet/scale/
  extents/views/BOM/files/checks plus:
  - `dimensions`: overall `overall_length`, `overall_width`, `overall_height`;
    each has `name`, `value_m`, `value_mm`, `view`, `placement`, `text`, `unit`,
    `reference_only`. Values come from the measured imported STEP bounding box.
  - `gdt`: `reference_only`, `standard_compliance` (none - not ASME/ISO
    certified), `datums` A/B/C (x/y/z normal reference planes), `frames` for
    overall profile and datum-C flatness with computed reference tolerances.
  - `tolerance_stack`: `reference_only`, `method`, `assumptions`, `axes`
    (`length`/`width`/`height`) with min/max instance positions, contributor
    counts and depth-limited contributor samples, `worst_case_m`, `rss_m`,
    `limit_m`, `passed`, and a note.
  - `review`: `checker_approval: "pending"`, `required: true`, required
    `fields` (`name`, `date`, `signature`), and a note.
  - `checks` also reports `dimensions_annotated`, `tolerance_stack_computed`,
    and `checker_approval_pending`.

`result.summary`: sheet size, scale, view count, visible path count, instance
count, BOM mass, dimension count, `tolerance_stack_passed`, `checker_approval`
(always `pending`), and warning.

## Views and sheet layout

- Geometry is imported from `assembly.step` with CadQuery/OCP. Views are
  hidden-line-removal projections of the real B-rep edges, not bounding boxes:
  TOP (plan), SIDE (longitudinal elevation), and FRONT (end elevation), with
  +Z up and +Y/+X as appropriate on paper. Visible edges only; hidden edges are
  omitted for clarity. The isometric view is added when the span is at most
  12 m and all four views fit at the chosen standard scale.
- HLR uses `HLRBRep_Algo` with a curve deflection of `0.0005 * max_span`
  (model mm). The projection is sampled from `VCompound`, `OutLineVCompound`,
  and `Rg1LineVCompound`, with duplicate polylines removed.
- Scale is selected from `1:1, 1:2, 1:5, 1:10, 1:20, 1:25, 1:50, 1:100,
  1:200, 1:250, 1:500, 1:1000`. The first scale where the views plus labels and
  dimension margins fit above the footer wins. Four-view layouts use a 2x2 grid
  (top, side / front, isometric). Three-view layouts place top left and side/
  front right. If four views do not fit, the isometric is dropped (truck pack).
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

## Measured performance (2026-12-28)

Measured with the pinned environment on the saved Gate G6 packs (new annotation
layout; previous phase 2 numbers are superseded):

| Pack | Span (m) | STEP MB | Scale | Views | Draw time (s) | SVG / PDF / JSON KB |
| --- | ---: | ---: | --- | ---: | ---: | --- |
| bicycle | 1.80 | 2.21 | 1:20 | 4 | 4.6 | 366 / 210 / 13 |
| car | 4.70 | 4.17 | 1:50 | 4 | 7.1 | 369 / 213 / 14 |
| truck | 8.50 | 7.47 | 1:50 | 3 | 9.3 | 265 / 157 / 14 |
| Boeing 757-200 | 47.32 | 19.37 | 1:500 | 3 | 20.0 | 235 / 135 / 13 |
| Airbus A380-800 | 72.72 | 52.37 | 1:1000 | 3 | 60.1 | 376 / 212 / 13 |

All five finish within the 240 s limit and every artifact is far below 5 MB.
The larger footer notes strip and the added dimension margins reduce some scales
versus the earlier unannotated sheets (car 1:25 -> 1:50, A380 1:500 -> 1:1000;
truck drops the isometric view). The A380 run is dominated by STEP import and
three HLR views. Repeated runs of the same inputs produce byte-identical SVG,
PDF, and JSON files. A separate text-box check on bicycle, A380, and fixture
A3/A4 sheets found zero overlapping annotation/title/notes text boxes.

## Tests

```bash
cd adapters/assembly_draw
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_adapter.py -q
```

13 tests cover: valid A3 drawing and all artifact hashes; extractable PDF text
and SVG paths; view aspect ratios derived from the real STEP extents;
dimensions/GD&T/tolerance/review fields and rendered text; tolerance stack-up
values from positions, patterns and hierarchy; a deliberately failing reference
stack reported without failing the drawing; byte-identical rebuilds; A4 +
custom title block; missing STEP; corrupt STEP; invalid AssemblySpec;
parent-cycle rejection; bad drawing_spec; wrong adapter/malformed request exits.

## Limits and failure behavior

- Concept GA sheet only, marked `CONCEPT - NOT FOR MANUFACTURE`. It is not a
  manufacturing drawing and has no section views, welding symbols, assembly
  instructions, full GD&T definition, or tolerance stack for manufacture.
- Overall L/W/H dimensions are measured STEP reference values in mm. They are
  not a substitute for a dimensional inspection or drawing standard.
- GD&T-style datum and feature-control frames are REFERENCE ONLY. They are not
  ASME Y14.5 or ISO 1101 compliant, and they do not define inspection or
  acceptance requirements.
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
