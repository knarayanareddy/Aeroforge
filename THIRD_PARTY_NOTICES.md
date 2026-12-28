# Third-party notices and reuse record

This file records the external projects, tools, and reference code used to build or verify the loop engine. The owner states that the license or permission needed to copy, reuse, and adapt any project referenced in the review and Gate 0 materials has been obtained. This inventory is not legal advice; confirm distribution obligations before shipping binaries or bundled code.

## Reference code reused

| Source | Snapshot / version | What was reused | Where it lives |
| --- | --- | --- | --- |
| AeroForge AI (`knarayanareddy/AEROFORGEAI`) | `main` commit `98227efeec6465a5886af5d643011032dd33f3d5`, 2026-12-24 | Locked properties, and the hidden-line-removal projection helpers (`_normalise`, `_headless_points`, `_component_polylines`, `_polyline_key`, `_project_view`, `_project_views`), adapted from `integration/aeroforge_integration/drawing_adapter.py` for OCP 7.9 and the loop drawing contract. | `adapters/draw/adapter.py`; assembly projection helper approach adapted further in `adapters/assembly_draw/adapter.py` |
| AeroForge AI review findings | Snapshot in `review/` | Problem framing, safety lessons, and the CAD QA and artifact-manifest ideas. No AeroForge runtime or service code is imported by the loop. | `docs/`, `crates/loop-core`, `adapters/cad_check` |

`adapters/draw/README.md` records the reused drawing helpers in more detail. AeroForge has no root license file in the reviewed snapshot; the owner's permission statement above is the basis for reuse.

## Vehicle reference data

The five benchmark packs use public, approximate dimensions and nominal material values only. No OEM drawings, proprietary geometry, or proprietary material data are included. Sources, assumptions, and limits are recorded in [`examples/vehicles/road_sources.md`](examples/vehicles/road_sources.md) and [`examples/vehicles/air_sources.md`](examples/vehicles/air_sources.md). The assembly layer adds no new third-party libraries: `assembly_integrity` uses CadQuery/OCP and NumPy; `assembly_draw` uses CadQuery/OCP and ReportLab.

## Gate 0 evaluated tools (not bundled in the loop runtime)

| Tool | Version | Role in this repo | License / notice |
| --- | --- | --- | --- |
| text-to-cad (`earthtojake/text-to-cad`) | `cad 0.11.30`, tag `v0.11.30`, commit `5ee29e3b846ac38c213a012f77926c92edc8de8a` | Gate 0 CAD, drawing, and FEA benchmark only. Its generated model/drawing scripts and results are evidence under `gate0/`. The loop uses its own CadQuery / Gmsh / CalculiX adapters. | MIT |
| SolidCraft CLI (`tangency-labs/solidcraft`) | `0.75.0`, archive SHA-256 `958562d0abc017656ba40feeff3d001ae7eaf769f72542215eda43d373886565` | Gate 0 CAD and drawing benchmark only. No binary is committed. | MIT OR Apache-2.0 (brand assets licensed separately) |
| Build123d (used inside text-to-cad Gate 0 runs) | Installed with `cad 0.11.30` | Gate 0 model scripts only. | Apache-2.0 (confirm bundled dependencies) |

## Runtime engine dependencies (installed outside the repo)

| Component | Version used | Role | License / notice |
| --- | --- | --- | --- |
| CadQuery | `2.8.0` | CAD build and independent STEP re-import/measurement | Apache-2.0 |
| OCP / OpenCASCADE Technology | OCP `7.9.3.1` | Geometry kernel behind CadQuery and drawing views | OCCT is LGPL-2.1-only with the OCCT exception; review notice and relinking obligations for the chosen distribution |
| Gmsh | `4.15.2` | External mesh generator invoked by the FEA adapter | GPLv2+ per AeroForge's matrix; confirm obligations for the distribution mode. It runs as a separate program. |
| CalculiX `ccx` | `2.24` | External 3-D finite-element solver | GPL-2.0; separate program, not linked into the loop binary |
| ezdxf | `1.4.2` | DXF writing and readback checks | MIT |
| ReportLab | `5.2.0` | Vector PDF drawing sheet | BSD-style |
| pypdf | installed in the tool env | PDF readback tests | BSD-style |
| NumPy | installed in the tool env | Array work in adapters/tests | BSD-3-Clause |
| pytest | installed in the tool env | Adapter and gate test runner | MIT |

The tool environment is created in `/tmp/loop-tools/gate0-env` by `scripts/setup_toolchain.sh`. The repository contains no copied engine binaries.

## Rust dependencies

The Rust workspace resolves its crates through `Cargo.lock`: `serde`, `serde_json`, `sha2`, `thiserror`, `clap`, `tempfile`, `uuid`, and their transitive dependencies. Their license texts are available from crates.io and the local Cargo registry; run `cargo metadata` or `cargo deny` before distribution.

## Not used in runtime

SU2, OpenFOAM, FieldCraft, Sculta, OpenMill, vcad, truck, Fornjot, OpenCADStudio, CADAM, and other projects named in the earlier review were considered for the engine choice. They are not runtime dependencies of this MVP. The Gate 0 comparison only ran text-to-cad and SolidCraft CLI.
