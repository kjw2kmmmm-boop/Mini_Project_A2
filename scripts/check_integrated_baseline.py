#!/usr/bin/env python3
"""Verify original team runtime assets against the historical integration manifest."""
import csv
import hashlib
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


def check(root=ROOT):
    with (root / "SOURCE_MANIFEST.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    runtime = [row for row in rows if row["destination"].split("/", 1)[0]
               in {"src", "models", "reference"}]
    errors = []
    if not runtime:
        errors.append("No runtime/reference entries in manifest")
    for row in runtime:
        path = root / row["destination"]
        if not path.is_file():
            errors.append(f"Missing: {row['destination']}")
        elif hashlib.sha256(path.read_bytes()).hexdigest() != row["sha256"]:
            errors.append(f"Changed: {row['destination']}")
    return len(runtime), errors


if __name__ == "__main__":
    count, errors = check()
    for error in errors:
        print("FAIL:", error)
    if errors:
        sys.exit(1)
    print(f"PASS: {count} original src/models/reference assets match SOURCE_MANIFEST.csv")
    print("Scope: manifest-listed files only; no ROS, no motion, no safety certification.")
