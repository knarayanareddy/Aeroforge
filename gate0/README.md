# Gate 0 — mounting-plate bake-off

**Date:** 2026-12-27  
**Decision:** Use **text-to-cad (cad 0.11.30)** first for CAD + drawings + FEA in the loop. Use **SolidCraft CLI v0.75.0** as the second CAD/editor and drawing engine for now. SolidCraft CLI has no FEA command; FieldCraft is a separate program and was not part of this comparison.

This folder records ten real, runnable mounting-plate examples and what each engine actually produced. Nothing in the result tables is inferred from a README or a build message.

## Tools and versions

| Tool | Version / identity | Evidence |
| --- | --- | --- |
| SolidCraft CLI | `0.75.0`; archive `solidcraft-cli-0.75.0-linux-x86_64.tar.gz`, SHA-256 `958562d0abc017656ba40feeff3d001ae7eaf769f72542215eda43d373886565` (matches release `SHA256SUMS.txt`) | `solidcraft-cli --version`, `run` / `eval` logs under `results/solidcraft/` |
| text-to-cad | `cad 0.11.30`; source tag `v0.11.30`, commit `5ee29e3b846ac38c213a012f77926c92edc8de8a` | `cad --version`, `cad run` / `cad step solve` logs under `results/text_to_cad/` |
| text-to-cad FEA solver | CalculiX `2.23` (pinned by `cad[calculix]`), C3D10 tets, netgen mesher | logs and `fea-result.json` per part |
| Independent STEP check | CadQuery `2.8.0` / OCP `7.9.3.1`, Python `3.11.18` | `cadquery_measure_step` inside `run_gate0.py` |
| Drawing inspection | ezdxf `1.4.2`, pypdf | `dxf_info` / `pdf_info` in each result |
| Shared inspection env | gmsh `4.15.2`, CalculiX `2.24`, Python `3.11.18` (under `/tmp/loop-tools/gate0-env`, not committed) | `SUMMARY.json` → `tool_versions` |

Tool binaries live under `/tmp/loop-tools/`; only the runner, logs, summary, and representative small artifacts are in `gate0/` (4.6 MB total at the end of this run).

## Ten examples

All dimensions are in millimetres in the tables below; the machine-readable file stores metres. Each plate is centred in X/Y, lies on Z = 0 with thickness T, has four corner fillets of radius R, and four through holes of diameter Ø at inset E from both edges.

| ID | Use | L × W × T (mm) | Corner R | Holes |
| --- | --- | --- | --- | --- |
| `plate-01-standard` | Standard equipment mounting plate | 120 × 80 × 6 | 4 | 4 × Ø8 at 12 |
| `plate-02-thin` | Thin cover mounting plate | 100 × 60 × 3 | 3 | 4 × Ø6 at 10 |
| `plate-03-heavy` | Heavy motor adapter plate | 160 × 100 × 10 | 6 | 4 × Ø10 at 15 |
| `plate-04-compact` | Compact sensor bracket plate | 80 × 50 × 5 | 2.5 | 4 × Ø6 at 9 |
| `plate-05-long` | Long rail mounting plate | 220 × 70 × 8 | 5 | 4 × Ø9 at 12 |
| `plate-06-wide` | Wide enclosure base plate | 140 × 120 × 6 | 8 | 4 × Ø10 at 18 |
| `plate-07-thick-small` | Thick tooling fixture plate | 90 × 70 × 16 | 4 | 4 × Ø8 at 11 |
| `plate-08-large` | Large machine base plate | 300 × 200 × 12 | 10 | 4 × Ø12 at 24 |
| `plate-09-narrow` | Narrow actuator mounting strip | 180 × 40 × 5 | 3 | 4 × Ø6 at 9 |
| `plate-10-custom` | Custom pump foot plate | 125 × 85 × 7.5 | 5 | 4 × Ø9 at 14 |

**Analysis case for every plate:** clamp the short face at minimum X; apply 500 N in −Z over the far short end face at maximum X. Material: nominal steel 1018, E = 205 GPa, ν = 0.29, yield = 370 MPa, density = 7850 kg/m³. Loop limits: safety factor ≥ 2.0 and tip deflection ≤ 1.0 mm. This is a screening case, not a customer load.

## Results

### Counts

| Engine | CAD built + verified | Drawing produced | FEA solved | Engine reported OK | Met both loop limits |
| --- | ---: | ---: | ---: | ---: | ---: |
| SolidCraft CLI 0.75.0 | **10 / 10** | **10 / 10** (PDF + DXF) | **0 / 10** (no FEA command) | — | — |
| text-to-cad 0.11.30 | **10 / 10** | **10 / 10** (PDF) | **10 / 10** | 5 / 10 | **4 / 10** |

For SolidCraft, "CAD built + verified" means the saved design was measured with `solidcraft-cli eval` and its volume matched the analytic plate volume within 0.1%. For text-to-cad, it means an independent CadQuery STEP re-import found one valid solid, exact volume, correct bounds, four holes at the expected centres, and four corner fillets.

### CAD and drawing

| Example | SolidCraft volume / analytic (error) | SolidCraft run | SolidCraft drawing | text-to-cad independent check | text-to-cad drawing |
| --- | --- | ---: | --- | --- | --- |
| plate-01-standard | 56,311.221 / 56,311.221 mm³ (0.0%) | 0.66 s | PDF + DXF; 3 model dims; 393 PDF text chars | 56,311.221 mm³ (0.0%); 4 holes, 4 fillets | PDF 57,498 B |
| plate-02-thin | 17,637.531 / 17,637.531 (0.0%) | 0.55 s | PDF + DXF; 3 model dims; 393 chars | 17,637.531 mm³ (0.0%); 4 holes, 4 fillets | PDF 54,260 B |
| plate-03-heavy | 156,549.381 / 156,549.381 (0.0%) | 0.63 s | PDF + DXF; 3 model dims; 395 chars | 156,549.381 mm³ (0.0%); 4 holes, 4 fillets | PDF 55,082 B |
| plate-04-compact | 19,407.688 / 19,407.688 (0.0%) | 0.87 s | PDF + DXF; 3 model dims; 395 chars | 19,407.688 mm³ (0.0%); 4 holes, 4 fillets | PDF 56,627 B |
| plate-05-long | 120,992.566 / 120,992.566 (0.0%) | 0.62 s | PDF + DXF; 3 model dims; 393 chars | 120,992.566 mm³ (0.0%); 4 holes, 4 fillets | PDF 56,811 B |
| plate-06-wide | 98,585.416 / 98,585.416 (0.0%) | 0.68 s | PDF + DXF; 3 model dims; 394 chars | 98,585.416 mm³ (0.0%); 4 holes, 4 fillets | PDF 57,658 B |
| plate-07-thick-small | 97,363.257 / 97,363.257 (0.0%) | 0.66 s | PDF + DXF; 3 model dims; 396 chars | 97,363.257 mm³ (0.0%); 4 holes, 4 fillets | PDF 55,495 B |
| plate-08-large | 713,541.239 / 713,541.239 (0.0%) | 0.84 s | PDF + DXF; 3 model dims; 396 chars | 713,541.239 mm³ (0.0%); 4 holes, 4 fillets | PDF 58,073 B |
| plate-09-narrow | 35,395.885 / 35,395.885 (0.0%) | 0.61 s | PDF + DXF; 3 model dims; 393 chars | 35,395.885 mm³ (0.0%); 4 holes, 4 fillets | PDF 58,516 B |
| plate-10-custom | 77,618.031 / 77,618.031 (0.0%) | 0.53 s | PDF + DXF; 3 model dims; 393 chars | 77,618.031 mm³ (0.0%); 4 holes, 4 fillets | PDF 57,270 B |

SolidCraft `run` times include building, drawing creation, and PDF/DXF export. text-to-cad build times were 0.29–5.43 s in the captured runs; drawing times are in each `result.json`.

**Drawing limits found:**

- SolidCraft: standard three views + isometric on an A3 sheet. `drawing.dimension.from_model` added 3 dimensions per plate; some sketch dimensions were skipped as `not_face_on` or `value_differs`, and spacing parameters are not supported yet. The PDF is searchable. The DXF export is line geometry only: `dimension_entities = 0`, `text_entities = 0` in the kept sample (`artifacts/solidcraft/plate-01-standard/drawing.dxf`). Do not treat the DXF as a finished annotated exchange drawing yet.
- text-to-cad: A3 PDF with overall width/height, `4× Ø` hole callout, and thickness dimension. Text is drawn as glyph outlines, so pypdf extracts 0 text characters. It is a visual PDF, not searchable text. It also emits no DXF.
- No machinist has reviewed either set of drawings yet. That is Gate 2 work.

### FEA (text-to-cad + CalculiX)

All ten parts solved. "Passed" means the solver produced a result **and** our loop limits (SF ≥ 2.0, U ≤ 1.0 mm) were both met. The engine's own `result.ok` was true for 5/10 because low margin can be a warning; this table uses the stricter loop rule.

| Example | Status | Safety factor | Max deflection (mm) | Peak von Mises (MPa) | Solve time |
| --- | --- | ---: | ---: | ---: | ---: |
| plate-01-standard | solved, below limits | 1.58 | 1.0004 | 234.1 | 41.8 s |
| plate-02-thin | solved, below limits | 0.37 | 6.115 | 997.7 | 28.2 s |
| plate-03-heavy | **passed** | 4.20 | 0.411 | 88.2 | 8.9 s |
| plate-04-compact | solved, below limits | 1.02 | 0.841 | 361.7 | 30.4 s |
| plate-05-long | solved, below limits | 1.19 | 3.003 | 310.1 | 18.0 s |
| plate-06-wide | solved, below limits | 2.17 | 1.050 | 170.1 | 30.6 s |
| plate-07-thick-small | **passed** | 12.35 | 0.0276 | 30.0 | 19.6 s |
| plate-08-large | **passed** | 6.75 | 0.750 | 54.8 | 6.9 s |
| plate-09-narrow | solved, below limits | 0.32 | 11.848 | 1,171.4 | 17.2 s |
| plate-10-custom | **passed** | 2.52 | 0.552 | 146.8 | 25.2 s |

The failing cases are real results: the thinner and longer plates do not meet the 500 N screening limits. A loop must be able to change the design or report "no feasible design"; it must not turn these into passes. Reaction force balanced the applied 500 N load in every solved result. text-to-cad automatically reran a finer mesh when the safety factor was below 3; the results above are the finer solve. We still need our own two-mesh refinement check in the loop (Gate 3). No `stress.png` was drawn because this sandbox has no X display; `result.json`, `result.vtu`, and `result.glb` were written in the temporary work folder. Only `fea-result.json` is kept per part.

## Recommendation

1. **Primary engine: text-to-cad 0.11.30 (build123d + its pinned CalculiX).** It is the only tested option that completed the full CAD → drawing → FEA chain on all ten plates in one tool. It built dependency-free STEP files, passing the independent CadQuery check 10/10. Its FEA gives stress, safety factor, deflection, and reaction force that the loop can use to decide pass/fail.
2. **Second engine: SolidCraft CLI 0.75.0.** It is much faster for CAD and produces a cleaner, searchable drawing PDF. Use it as an editor/alternative CAD path and for drawing comparison. Do not use it for FEA in this loop: the CLI has no stress solve command. Its DXF export still needs an annotation pass.
3. **Keep our own gates.** Neither engine's "built" message is approval. The new loop must:
   - re-import STEP in an independent process and check bounds, volume, hole count and positions, and validity;
   - apply its own safety-factor and deflection limits, because text-to-cad's `margin` can be a warning;
   - run a second, finer mesh and compare results before passing the FEA gate;
   - generate CAM from the verified model and run stock-removal and collision simulation (not part of Gate 0);
   - own the deterministic pass/fail decision in Rust.

## Files and reproduction

- `gate0/examples.json` — ten examples, material, analysis case, limits.
- `gate0/run_gate0.py` — reproducible runner for both engines. It records per-example JSON, logs, and artifact hashes.
- `gate0/SUMMARY.json` — machine-readable counts, per-part metrics, versions, and recommendation.
- `gate0/results/<engine>/<id>/` — `result.json`, scripts, studies, stdout/stderr logs, face lists, `run-results.json`, `measure.json`.
- `gate0/artifacts/<engine>/<id>/` — kept STEP, drawing PDF, `fea-result.json`; representative SolidCraft DXF for `plate-01-standard`.
- `/tmp/loop-tools/gate0-work/` — temporary full outputs (STL, VTU, GLB, all SolidCraft DXFs, working `.sc` files); not in the repo.

Re-run with:

```bash
# SolidCraft and text-to-cad, one or all examples
/tmp/loop-tools/gate0-env/bin/python gate0/run_gate0.py --engine solidcraft
/tmp/loop-tools/gate0-env/bin/python gate0/run_gate0.py --engine text_to_cad --only plate-01-standard
/tmp/loop-tools/gate0-env/bin/python gate0/run_gate0.py --summary-only
```

Environment notes for reproduction:

- SolidCraft binary: `SOLIDCRAFT_BIN` or the default under `/tmp/loop-tools/solidcraft/`.
- text-to-cad binary: `T2C_CAD_BIN` or `/tmp/loop-tools/t2c-venv/bin/cad`. The `cad` server must be running (`cad server start`).
- The text-to-cad drawing path needs a font in `~/.fonts` (DejaVuSans works); after adding fonts, delete `~/.cache/ezdxf/font_manager_cache.json` if the cache was built empty.
- `LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib` supplies OpenCascade/GL libraries for the Python processes in this sandbox.
- `run_gate0.py` writes `SUMMARY.json` from all existing per-example results, so `--summary-only` is safe after a partial rerun.
