# assembly_draw adapter

Builds a concept general-arrangement (GA) drawing for a multi-part assembly
from real STEP geometry. Contract: [`docs/ASSEMBLY_PHASE2.md`](../../docs/ASSEMBLY_PHASE2.md)
section 4; base assembly spec: [`docs/ASSEMBLY_CONTRACTS.md`](../../docs/ASSEMBLY_CONTRACTS.md).

This is **not** a manufacturing release. It has no dimensions, GD&T, section
views, tolerance stack-up, or human checker approval. Every sheet carries
`CONCEPT - NOT FOR MANUFACTURE`.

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

- `assembly_drawing.svg` — valid SVG with real projected view paths, title
  block, and BOM summary table.
- `assembly_drawing.pdf` — one-page vector PDF with extractable title-block
  text; deterministic bytes via ReportLab invariant mode.
- `assembly_drawing.json` (`loop.assembly-drawing.v1`) — sheet size, scale,
  measured STEP extents, per-view path counts and sheet bounds, BOM summary,
  files, checks, warning, and limits.

`result.summary`: sheet size, scale, view count, visible path count, instance
count, BOM mass, warning.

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
  1:200, 1:250, 1:500, 1:1000`. The first scale where the views plus labels fit
  above the footer wins. Large airliners use a three-view layout to keep a
  larger scale than a four-view layout would allow.
- The footer has a seven-row title block and a three-column BOM summary table
  (subsystem, quantity, mass). A3 uses a 54 mm footer; A4 uses 46 mm.

## Measured performance (2026-12-28)

Measured with the pinned environment on the saved Gate G6 packs:

| Pack | Span (m) | STEP MB | Scale | Views | Draw time (s) | SVG / PDF / JSON KB |
| --- | ---: | ---: | --- | ---: | ---: | --- |
| bicycle | 1.80 | 2.16 | 1:20 | 4 | 3.8 | 353 / 201 / 4 |
| car | 4.70 | 4.12 | 1:25 | 4 | 4.6 | 367 / 212 / 4 |
| truck | 8.50 | 7.41 | 1:50 | 4 | 6.7 | 370 / 211 / 5 |
| Boeing 757-200 | 47.32 | 19.31 | 1:250 | 3 | 13.1 | 231 / 133 / 4 |
| Airbus A380-800 | 72.72 | 52.31 | 1:500 | 3 | 37.7 | 375 / 212 / 4 |

All five finish within the 240 s limit and every artifact is far below 5 MB.
The A380 step is dominated by STEP import (~10 s), shape validation (~4 s), and
three HLR views (~10 s each). Repeated runs of the same inputs produce
byte-identical SVG, PDF, and JSON files.

## Tests

```bash
cd adapters/assembly_draw
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_adapter.py -q
```

10 tests cover: valid A3 drawing and all artifact hashes; extractable PDF text
and SVG paths; view aspect ratios derived from the real STEP extents;
byte-identical rebuilds; A4 + custom title block; missing STEP; corrupt STEP;
invalid AssemblySpec; parent-cycle rejection; bad drawing_spec; wrong
adapter/malformed request exits.

## Limits and failure behavior

- Concept GA sheet only: no dimensions, tolerances, GD&T, sections, callouts,
  welding symbols, or assembly instructions.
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
