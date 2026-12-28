# CAD check adapter

Independently re-imports `model.step` from a job directory and checks it against the `DesignSpec`. It never reads `build-meta.json`.

## Usage

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python adapters/cad_check/adapter.py \
  --request /path/to/request.json --out /path/to/job-dir
```

The job directory must contain `model.step`. The request is a `loop.adapter-request.v1` envelope with `adapter: "cad_check"` and a `design_spec`.

## Checks

- One valid solid (`valid_solid`, `single_solid`).
- Bounds match expected within 0.01 mm.
- Volume matches the analytic rounded-plate volume minus four holes within 0.5%.
- Mass matches measured volume times 7850 kg/m³ within 0.5%.
- Exactly four full-round vertical through cylinders at diameter `D`, with centers within 0.1 mm of the contract positions.
- Four partial vertical cylinders of radius `R` in the four corner zones when `R > 0`, and no partial cylinders when `R = 0`. Full-circle holes and quarter-circle fillets are separated by angular span, so equal `R = D/2` works.

## Outputs

- `geometry-qa.json` — schema `loop.geometry-qa.v1`.
- `result.json` — adapter result. Its artifact list contains only `geometry-qa.json` with bytes and SHA-256.

A failed geometry check writes a valid QA record with `passed: false`, a failed `result.json` with `error.code = "geometry_qa_failed"`, and exits 0. Malformed envelopes, invalid design specs, or a missing engine are reported separately; malformed envelopes and missing engines exit 2, while invalid design specs write a failed result and exit 0.

## Tests

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest \
  adapters/cad_check/test_cad_check_adapter.py -q
```

The suite covers missing STEP, swapped STEP, removed holes, moved holes, corrupt STEP, zero-fillet plates, unexpected fillets, forged `build-meta.json`, and invalid design specs.
