#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Packages the Blender extension into a temp dir and checks the zip: argv[1] = miyura.dll."""
import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import unittest
import zipfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DLL = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 and os.path.isfile(sys.argv[1]) else os.path.join(ROOT, "build", "msvc", "Release", "miyura.dll")
sys.argv = sys.argv[:1]
EXPECT = {
    "blender_manifest.toml", "__init__.py", "assets.py", "bake.py", "bridge.py", "diag.py", "preview.py", "sampling.py", "ui.py", "vrm.py",
    "NOTICE.txt", "lib/miyura.dll", "presets/default_presets.json", "presets/naming_rules.json",
    "presets/ui_zh.json",
}


class TestPackage(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix="miyura_pkgtest_")
        env = {k: v for k, v in os.environ.items() if k != "MIYURA_BLENDER_EXE"}
        r = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "package_blender.py"), "--dll", DLL, "--out", cls.tmp.name],
                           capture_output=True, text=True, env=env)
        assert r.returncode == 0, r.stdout + r.stderr
        cls.zip = os.path.join(cls.tmp.name, [n for n in os.listdir(cls.tmp.name) if n.endswith(".zip")][0])

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_zip_layout(self):
        self.assertRegex(os.path.basename(self.zip), r"^miyura_blender-\d+\.\d+\.\d+-windows-x64\.zip$")
        with zipfile.ZipFile(self.zip) as z:
            self.assertIsNone(z.testzip())
            self.assertEqual(set(z.namelist()), EXPECT)  # manifest at root, no __pycache__, nothing else
            with open(DLL, "rb") as f:
                self.assertEqual(z.read("lib/miyura.dll"), f.read())
            for arc, src in (
                ("presets/default_presets.json", os.path.join(ROOT, "rig", "presets", "default_presets.json")),
                ("presets/naming_rules.json", os.path.join(ROOT, "rig", "presets", "naming_rules.json")),
                ("presets/ui_zh.json", os.path.join(ROOT, "hosts", "blender", "miyura_blender", "presets", "ui_zh.json")),
            ):
                raw = z.read(arc)
                with open(src, "rb") as f:
                    self.assertEqual(raw, f.read())
                json.loads(raw.decode("utf-8"))
            for n in EXPECT:
                if n.endswith((".py", ".toml", ".txt", ".json")):
                    self.assertNotIn(b"\r\n", z.read(n), f"{n} has CRLF")

    def test_extracted_package_finds_dll_and_presets(self):
        with tempfile.TemporaryDirectory(prefix="miyura_unz_") as d, zipfile.ZipFile(self.zip) as z:
            z.extractall(d)
            saved = os.environ.pop("MIYURA_RIG_DLL", None)
            saved_new = os.environ.pop("MIYURA_DLL", None)
            try:
                spec = importlib.util.spec_from_file_location("_bridge_pkg", os.path.join(d, "bridge.py"))
                b = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(b)
                norm = os.path.normcase
                self.assertEqual(norm(b.default_dll_path()), norm(os.path.join(d, "lib", "miyura.dll")))
                self.assertEqual(norm(b.default_presets_dir()), norm(os.path.join(d, "presets")))
                self.assertTrue(os.path.isfile(os.path.join(b.default_presets_dir(), "ui_zh.json")))
                meta = b.get_param_meta()  # loads the bundled DLL
                self.assertGreaterEqual(len(meta), 20)
                for item in meta:
                    self.assertIsInstance(item, tuple)
                    self.assertEqual(len(item), 5)
                    info, name, unit, group_zh, label_zh = item
                    self.assertIsInstance(info, b.ParamInfo)
                    self.assertTrue(name)
                    for zh in (group_zh, label_zh):
                        self.assertIsInstance(zh, str)
                        self.assertTrue(zh)
                        self.assertTrue(any("\u4e00" <= c <= "\u9fff" for c in zh), f"missing Chinese chars in {zh!r}")
            finally:
                if saved is not None:
                    os.environ["MIYURA_RIG_DLL"] = saved
                if saved_new is not None:
                    os.environ["MIYURA_DLL"] = saved_new


if __name__ == "__main__":
    unittest.main(verbosity=2)
