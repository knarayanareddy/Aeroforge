# loop-core

Deterministic v1 contracts for the CAD/CAM/FEA loop engine.

This crate contains:

- `DesignSpec`, `AnalysisSpec`, and `Constraints` with strict validation and `deny_unknown_fields`.
- The `steel_1018_nominal` material table and analytic rounded-plate volume/mass.
- Adapter request/result envelopes and domain result schemas (`loop.geometry-qa.v1`, `loop.fea-result.v1`).
- Manifest (`loop.manifest.v1`) and session (`loop.session.v1`) types.
- SHA-256 helpers, canonical JSON hashing, mesh-change math, and UTC timestamps.

It does not start engines, touch the network, or write files. `loop-engine` owns process execution, artifact verification, and persistence.

See [`docs/CONTRACTS.md`](../../docs/CONTRACTS.md) for the authoritative contract. Run tests with:

```bash
cargo test -p loop-core
```
