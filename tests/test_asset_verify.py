"""Portable dependency and offline integrity checks without any network access."""

import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/mujoco/scripts"))
from mujoco_asset_verify import model_digest, model_manifest, verify_source


class AssetVerificationTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.package = self.root / "project"
        self.package.mkdir()

    def test_source_and_optional_git_blobs(self):
        item = self.package / "color.jpg"
        item.write_bytes(b"abc")
        source = self.package / "source.json"
        manifest = {"sha256": {item.name: hashlib.sha256(b"abc").hexdigest()}}
        source.write_text(json.dumps(manifest))
        self.assertEqual(verify_source(source), 1)
        manifest["git_blobs"] = {item.name: hashlib.sha1(b"blob 3\0abc").hexdigest()}
        source.write_text(json.dumps(manifest))
        self.assertEqual(verify_source(source), 1)
        manifest["git_blobs"][item.name] = "0" * 40
        source.write_text(json.dumps(manifest))
        with self.assertRaisesRegex(ValueError, "Git blob mismatch"):
            verify_source(source)
        item.write_bytes(b"XYZ")
        with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
            verify_source(source)
        item.unlink()
        with self.assertRaises(FileNotFoundError):
            verify_source(source)

    def test_untrusted_source_paths(self):
        outside = self.root / "outside"
        outside.write_bytes(b"a")
        (self.package / "link").symlink_to(outside)
        source = self.package / "source.json"
        for name in (
            "../outside",
            str(outside),
            "link",
            r"C:\item",
            "a/../b",
            "https://host/asset",
        ):
            with self.subTest(name=name), self.assertRaises(ValueError):
                source.write_text(json.dumps({"sha256": {name: hashlib.sha256(b"a").hexdigest()}}))
                verify_source(source)
        source.write_text('{"sha256": {}}')
        with self.assertRaises(ValueError):
            verify_source(source)

    def test_nested_includes_and_portable_hash(self):
        scenes = self.package / "scenes" / "mujoco"
        scenes.mkdir(parents=True)
        scene = scenes / "factory.xml"
        scene.write_text(
            '<mujoco><compiler meshdir="../../assets"/><include file="arm.xml"/></mujoco>'
        )
        (scenes / "arm.xml").write_text('<mujoco><include file="links.xml"/></mujoco>')
        (scenes / "links.xml").write_text('<mujoco><asset><mesh file="part.obj"/></asset></mujoco>')
        mesh = self.package / "assets" / "part.obj"
        mesh.parent.mkdir()
        mesh.write_text("v 0 0 0\n")
        files = model_manifest(scene)["sha256"]
        self.assertEqual(len(files), 4)
        self.assertIn("assets/part.obj", files)
        digest = model_digest(scene)
        copy = shutil.copytree(self.package, self.root / "copy")
        (copy / ".git").mkdir()
        self.assertEqual(digest, model_digest(copy / "scenes/mujoco/factory.xml", root=self.root))
        self.assertEqual(digest, model_digest(copy / "scenes/mujoco/factory.xml"))
        mesh.write_text("v 0 0 1\n")
        self.assertNotEqual(digest, model_digest(scene))
        with self.assertRaisesRegex(ValueError, "outside"):
            model_digest(scene, root=scenes)
        mesh.unlink()
        with self.assertRaises(FileNotFoundError):
            model_digest(scene)

    def test_nonportable_xml_reference(self):
        other = self.package / "included.xml"
        other.write_text("<mujoco><worldbody/></mujoco>")
        scene = self.package / "scene.xml"
        scene.write_text(f'<mujoco><include file="{other}"/></mujoco>')
        with self.assertRaisesRegex(ValueError, "relative path"):
            model_digest(scene)

    def test_cli_checks_new_manifest_and_identifies_drift(self):
        script = (
            Path(__file__).resolve().parents[1] / "skills/mujoco/scripts/mujoco_asset_verify.py"
        )
        scene = self.package / "scene.xml"
        scene.write_text('<mujoco><include file="arm.xml"/></mujoco>')
        arm = self.package / "arm.xml"
        arm.write_text("<mujoco><worldbody/></mujoco>")
        manifest = self.package / "dependencies.json"
        command = [sys.executable, str(script), str(scene)]
        write = [*command, "--write", str(manifest)]
        check = [*command, "--check", str(manifest)]
        baseline = subprocess.run(write, check=True, capture_output=True)
        actual = subprocess.run(check, check=True, capture_output=True)
        self.assertEqual(baseline.stdout, actual.stdout)
        self.assertNotIn(str(self.root), manifest.read_text())
        arm.write_text("<mujoco><worldbody><body/></worldbody></mujoco>")
        self.assertNotEqual(subprocess.run(write, capture_output=True).returncode, 0)
        actual = subprocess.run(check, capture_output=True, text=True)
        self.assertNotEqual(actual.returncode, 0)
        self.assertIn("SHA-256 mismatch: arm.xml", actual.stderr)
