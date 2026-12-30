#!/usr/bin/env python3
"""Separate-process STEP re-measurement helper for assembly_draw.

Run as a fresh Python process by the drawing adapter. It imports only the
standard library and CadQuery/OpenCascade, re-imports the STEP file, and prints
one JSON object with SHA-256, solid count, and overall bounding-box extents in
metres. It does not import the builder, adapter code, spec contract, or any
metadata/BOM.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from pathlib import Path

MAX_STEP_BYTES = 96_000_000
SCHEMA = "loop.step-remeasurement.v1"


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        while True:
            chunk = handle.read(1024 * 1024)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Independent STEP extents re-measurement")
    parser.add_argument("--step", required=True)
    args = parser.parse_args(argv)
    path = Path(args.step)
    try:
        meta = path.lstat()
    except OSError as exc:
        print(f"step is missing: {exc}", file=sys.stderr)
        return 2
    if path.is_symlink() or not path.is_file():
        print("step path is not a regular file", file=sys.stderr)
        return 2
    if meta.st_size <= 0 or meta.st_size > MAX_STEP_BYTES:
        print(f"step file size {meta.st_size} is outside allowed bounds", file=sys.stderr)
        return 2
    try:
        import cadquery as cq
    except Exception as exc:  # noqa: BLE001
        print(f"cadquery import failed: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2
    try:
        before = _sha256_file(path)
        workplane = cq.importers.importStep(str(path.resolve()))
        solids = workplane.solids().vals()
        if not solids:
            print("STEP contains no solids", file=sys.stderr)
            return 2
        box = workplane.val().BoundingBox()
        extents = {
            "length": float(box.xlen) / 1000.0,
            "width": float(box.ylen) / 1000.0,
            "height": float(box.zlen) / 1000.0,
        }
        after = _sha256_file(path)
    except Exception as exc:  # noqa: BLE001
        print(f"STEP re-import failed: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2
    if before != after:
        print("STEP changed during re-measurement", file=sys.stderr)
        return 2
    if not all(math.isfinite(value) and value > 0.0 for value in extents.values()):
        print("re-measured extents are not finite positive values", file=sys.stderr)
        return 2
    record = {
        "schema": SCHEMA,
        "sha256": before,
        "solid_count": len(solids),
        "extents_m": extents,
        "child_pid": os.getpid(),
        "execution": "separate_process",
    }
    print(json.dumps(record, sort_keys=True, separators=(",", ":"), allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
