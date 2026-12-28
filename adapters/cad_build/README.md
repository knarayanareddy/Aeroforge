# CAD build adapter

Builds the v1 `mounting_plate` part family with CadQuery/OpenCascade and writes `model.step`.

## Usage

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python adapters/cad_build/adapter.py \
  --request /path/to/request.json --out /path/to/job-dir
```

The request is a `loop.adapter-request.v1` envelope with `adapter: "cad_build"` and a `design_spec` (`loop.design-spec.v1`). Geometry is built in millimetres with bounds `x in [0,L]`, `y in [0,W]`, `z in [0,T]`. The four vertical corner edges are filleted by `R`; the four through holes use diameter `D` at the contract centers.

## Outputs

- `model.step` — STEP model. The `FILE_NAME` timestamp is fixed so identical designs produce identical bytes and hashes.
- `build-meta.json` — schema `loop.build-meta.v1`, engine version, dimensions, bounds, volume, mass, and hole centers.
- `result.json` — adapter result with SHA-256 and byte count for each artifact.

`build` does not approve its own geometry. Run `adapters/cad_check` afterward.

## Limits and failure behavior

- v1 supports only `mounting_plate`, `steel_1018_nominal`, and exactly four holes.
- Dimensions are limited to 10 m. Minimum 1 mm walls, hole spacing, and hole-to-fillet clearance are enforced.
- Invalid design specs produce a failed `result.json` with `error.code = "invalid_design_spec"` and exit 0. Malformed request envelopes or a missing engine exit 2.
- Stale `model.step` and `build-meta.json` are removed before a rebuild, including when the new design is rejected.

## Tests

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest adapters/cad_build/test_adapter.py -q
```

The suite builds and independently checks all ten plates in `gate0/examples.json`, covers invalid specs, deterministic rebuilds, and invocation from another working directory.
