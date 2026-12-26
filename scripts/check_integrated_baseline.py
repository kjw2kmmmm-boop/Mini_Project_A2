#!/usr/bin/env python3
"""Verify preserved team assets and explicitly enumerated V3 packaging cleanup."""
import csv
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


def check(root=ROOT):
    with (root / "SOURCE_MANIFEST.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    runtime = {row["destination"]: row["sha256"] for row in rows
               if row["destination"].split("/", 1)[0] in {"src", "models", "reference"}}
    cleanup = root / "docs/v3_cleanup_manifest.json"
    allowed = json.loads(cleanup.read_text()) if cleanup.is_file() else {"removed": [], "updated": {}}
    removed = set(allowed["removed"])
    updated = allowed["updated"]
    errors = []
    if not runtime:
        errors.append("No runtime/reference entries in manifest")
    if (removed | updated.keys()) - runtime.keys() or removed & updated.keys():
        errors.append("Cleanup manifest entries must be disjoint original runtime paths")
    for name in removed:
        if (root / name).exists():
            errors.append(f"Removed path restored: {name}")
    count = 0
    for name, expected in runtime.items():
        if name in removed:
            continue
        path = root / name
        count += 1
        if not path.is_file():
            errors.append(f"Missing: {name}")
        elif hashlib.sha256(path.read_bytes()).hexdigest() != updated.get(name, expected):
            errors.append(f"Changed: {name}")
    return count, errors


if __name__ == "__main__":
    count, errors = check()
    for error in errors:
        print("FAIL:", error)
    if errors:
        sys.exit(1)
    print(f"PASS: {count} remaining src/models/reference assets match original or explicit cleanup hashes")
    print("Scope: manifest-listed files only; no ROS, no motion, no safety certification.")
