"""Tests for opt-in read-only checks; no ROS or hardware."""
import hashlib
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from check_integrated_baseline import check
from integrated_runtime_check import inside, interpreter_for


class DiagnosticsTests(unittest.TestCase):
    def test_manifest_checks_runtime_not_historical_docs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "src").mkdir()
            source = root / "src/module.py"
            source.write_bytes(b"original")
            sha = hashlib.sha256(b"original").hexdigest()
            (root / "SOURCE_MANIFEST.csv").write_text(
                f"destination,source,sha256\nsrc/module.py,original,{sha}\n"
                "docs/README.md,original,outdated\n")
            self.assertEqual(check(root), (1, []))
            source.write_bytes(b"changed")
            self.assertEqual(check(root), (1, ["Changed: src/module.py"]))
            source.unlink()
            self.assertEqual(check(root), (1, ["Missing: src/module.py"]))

    def test_absolute_and_env_shebang(self):
        with tempfile.TemporaryDirectory() as directory:
            entry = Path(directory) / "entry"
            entry.write_text("#!/opt/test/bin/python3\n")
            with patch("integrated_runtime_check.os.access", return_value=True):
                self.assertEqual(interpreter_for(entry), "/opt/test/bin/python3")
            entry.write_text("#!/usr/bin/env python3\n")
            with patch("integrated_runtime_check.shutil.which", return_value="/venv/bin/python3"):
                self.assertEqual(interpreter_for(entry), "/venv/bin/python3")
            entry.write_text("#!/bin/sh\n")
            with self.assertRaises(ValueError):
                interpreter_for(entry)

    def test_other_overlay_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            install = root / "install"
            install.mkdir()
            inside(install / "pkg", install)
            with self.assertRaises(ValueError):
                inside(root / "other/install/pkg", install)


if __name__ == "__main__":
    unittest.main()
