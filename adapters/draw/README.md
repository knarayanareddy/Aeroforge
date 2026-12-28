# Engineering drawing adapter (`draw`)

Generates a four-view engineering drawing from the verified STEP model for the `mounting_plate` family. It is a separate-process adapter; it does not approve geometry or decide design constraints.

## Usage

```bash
export LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib
/tmp/loop-tools/gate0-env/bin/python adapters/draw/adapter.py \
  --request /path/to/job/request.json \
  --out /path/to/job
```

`--out` must contain `model.step` and `geometry-qa.json` (schema `loop.geometry-qa.v1`, `passed: true`, every QA check true). The request follows `docs/CONTRACTS.md` (`loop.adapter-request.v1`, `adapter: "draw"`). `input.drawing_spec` is optional and accepts only:

| Field | Default | Limits |
| --- | --- | --- |
| `title` | `MOUNTING PLATE` | 1–80 chars |
| `drawing_number` | `LOOP-MP-001` | 1–32 chars |
| `revision` | `A` | 1–8 chars |
| `material` | `STEEL 1018` | 1–40 chars |
| `sheet_size` | `A3` | `A3` or `A4` |
| `project` | `LOOP ENGINE` | 1–40 chars |

## Outputs

| File | Contents |
| --- | --- |
| `drawing.svg` | Vector sheet with border, real HLR views, hidden lines, dimensions, hole callout and title block |
| `drawing.dxf` | R2018 DXF with layers `OUTLINE`, `HIDDEN`, `DIM`, `TITLE`, `BORDER`; four native `DIMENSION` entities (overall length, width, thickness, and diameter/quantity callout); title block `TEXT` |
| `drawing.pdf` | One vector page with readable Helvetica text (title block, view labels, dimensions and hole callout) |
| `drawing.json` | Schema `loop.drawing.v1`: title block, sheet, scale, view edge counts, dimensions with values in mm, file hashes, checks and limits |
| `result.json` | Schema `loop.adapter-result.v1` with status, engine versions, summary and artifact hashes |

Views are front, top, right and isometric. Dimensions are overall length, overall width, thickness, and `4 x Ø<D>` for the four through holes. Plates are drawn at true millimetre scale when they fit; the largest scale in `{2, 1.5, 1, 0.8, 0.6, 0.5, 0.4, 0.3, 0.25, 0.2, ...}` that fits the sheet is selected.

## Implementation and reuse

- The hidden-line-removal projection helpers (`_normalise`, `_headless_points`, `_component_polylines`, `_polyline_key`, `_project_view`, `_project_views`) are adapted from `review/repo/integration/aeroforge_integration/drawing_adapter.py` in the AeroForge AI snapshot at commit `98227ef` (owner states permission to reuse; record in `THIRD_PARTY_NOTICES.md`). They were changed to the OCP 7.9 edge-cast API (`TopoDS.Edge`) and to raise adapter-specific errors.
- The sheet layout, dimension callout layout, SVG/PDF/DXF renderers, request validation and fail-closed checks were written for this adapter.
- Runtime libraries: CadQuery/OCP, ezdxf (`R2018`), ReportLab.

## Checks

The adapter fails closed on a malformed request, wrong schema, bad design rules, missing STEP, missing or failed QA, invalid STEP, invalid output, missing native dimensions, DXF audit errors, non-one-page PDF, missing title/dimension text, or output over 2 MB. It removes stale drawing files on every run and writes a failed `result.json` with a stable error code; the process exits non-zero on failure.

DXF `CLASSES` records are sorted after export because ezdxf otherwise emits them in Python set order. With that normalisation, SVG, DXF, PDF and drawing JSON are byte-identical across reruns.

## Tests

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest adapters/draw/test_adapter.py -q
```

Last run: **20 passed** in 32.36 s. Tests cover A3 and A4 plates, three real plate geometries, artifact hashes and sizes, DXF readback/audit/native dimensions/layers/title text, PDF one-page text extraction, SVG XML and real HLR paths, title-block/view separation, deterministic reruns, failed/unclean QA, missing QA/STEP, and nine malformed-request cases.

## Limits

- Two-dimensional drawing only. No GD&T, tolerance stack-up, surface-finish symbols, weld symbols, parts lists, assembly views, or 3D annotations.
- Dimensions come from the validated `DesignSpec`; the STEP is independently re-imported for views and QA must already have passed. This is not a substitute for a machinist's review.
- Text width estimation for fitting long title-block strings is approximate. Hard limits on field lengths keep text inside the cells.
- Hole callout uses the upper-right hole in the top view. The DXF diameter dimension uses the standard `%%c` diameter code; SVG and PDF show `Ø`.
- No auto-dimensioning of arbitrary features beyond the v1 mounting-plate contract.
