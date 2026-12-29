"""Calibrated sensor checks use real MuJoCo rays without requiring a graphics context."""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/mujoco/scripts"))
import mujoco_camera_check as camera  # noqa: E402


class CameraCheck(unittest.TestCase):
    def setUp(self):
        self.model = mj.MjModel.from_xml_string("""
            <mujoco><worldbody>
              <geom name="table" type="box" pos="0 0 -.1" size="5 5 .1"/>
              <camera name="top" pos="0 0 2" fovy="90"/>
              <camera name="ortho" pos="0 0 2" projection="orthographic" fovy="2"/>
              <camera name="lens" pos="0 0 2" sensorsize=".03 .02" resolution="640 480"
                      focalpixel="320 240" principalpixel="65 -28"/>
              <body name="mount" pos="0 0 1">
                <joint type="slide" axis="1 0 0"/>
                <geom name="proxy" type="box" group="3" size=".8 .8 .1"/>
                <camera name="arm/wrist" pos="0 0 1"/>
              </body>
            </worldbody></mujoco>
        """)
        self.data = mj.MjData(self.model)
        self.data.qpos[0] = 0.25
        self.data.time = 0.75
        mj.mj_forward(self.model, self.data)

    def view(self, name, width=320, height=240):
        return camera.calibration(self.model, self.data, self.model.camera(name).id, width, height)

    def test_calibration_accounts_for_lens_and_moving_mount(self):
        k = [[120, 0, 160], [0, 120, 120], [0, 0, 1]]
        np.testing.assert_allclose(self.view("top")["K"], k)
        np.testing.assert_allclose(self.view("ortho")["K"], k)
        self.assertEqual(self.view("ortho")["projection"], "orthographic")
        np.testing.assert_allclose(
            self.view("lens")["K"], [[160, 0, 127.5], [0, 120, 134], [0, 0, 1]], atol=3e-5
        )
        wrist = self.view("arm/wrist")
        self.assertEqual(wrist["time_s"], 0.75)
        self.assertEqual(wrist["position_m"], [0.25, 0, 2])
        np.testing.assert_allclose(wrist["rotation_blender"], np.eye(3))
        np.testing.assert_allclose(wrist["rotation_RDF_to_world"], np.diag([1, -1, -1]))
        with self.assertRaises(ValueError):
            self.view("top", width=0)

    def test_instance_ids_preserve_background_and_non_geom_labels(self):
        geom = int(mj.mjtObj.mjOBJ_GEOM)
        raw = np.array([[[0, geom], [-1, -1], [1, geom], [0, int(mj.mjtObj.mjOBJ_SITE)]]])
        ids, bodies = camera.instance_ids(self.model, raw)
        np.testing.assert_array_equal(ids, [[0, -1, 1, -1]])
        np.testing.assert_array_equal(bodies, [[0, -1, self.model.body("mount").id, -1]])
        raw[0, 0, 0] = self.model.ngeom
        with self.assertRaises(ValueError):
            camera.instance_ids(self.model, raw)

    def test_rays_reject_wrong_depth_ids_and_visibility(self):
        ids = np.zeros((48, 64), dtype=np.int32)
        depth = np.full_like(ids, 2.0, dtype=np.float32)

        def check(name, labels, z, groups=(0,)):
            mask = camera.options(groups).geomgroup
            return camera.check_rays(
                self.model, self.data, self.view(name, 64, 48), labels, z, mask
            )

        for name in ("top", "ortho", "lens"):
            report = check(name, ids, depth)
            self.assertTrue(report["ok"], report)
            self.assertEqual(report["depth_matches"], report["sampled"])
        self.assertFalse(check("top", ids, depth + 0.1)["ok"])
        self.assertFalse(check("top", ids + 1, depth)["ok"])
        self.assertFalse(check("top", ids - 1, depth)["ok"])
        self.assertFalse(check("top", ids, depth, (0, 3))["ok"])
        with self.assertRaises(ValueError):
            check("top", ids, depth[1:])

    def test_projected_box_has_correct_footprint_and_axial_depth(self):
        rows, cols = np.indices((48, 64))
        groups = camera.options([0, 3]).geomgroup
        for name, scale in (("top", 0.9 / 24), ("ortho", 1 / 24)):
            # The raised box top is 0.9 m below the lens and 0.25 m right of center.
            x, y = (cols + 0.5 - 32) * scale, (rows + 0.5 - 24) * scale
            inside = (np.abs(x - 0.25) < 0.8) & (np.abs(y) < 0.8)
            ids = inside.astype(np.int32)
            z = np.where(inside, 0.9, 2.0)
            view = self.view(name, 64, 48)
            report = camera.check_rays(self.model, self.data, view, ids, z, groups)
            self.assertTrue(report["ok"], report)
            self.assertEqual(report["depth_matches"], report["sampled"])

    @patch.object(mj, "Renderer")
    def test_capture_separates_labels_and_checks_blank_frames(self, renderer):
        rgb = np.zeros((48, 64, 3), dtype=np.uint8)
        rgb[0, 0] = 100
        depth = np.full((48, 64), 2.0, dtype=np.float32)
        seg = np.zeros((48, 64, 2), dtype=np.int32)
        seg[..., 1] = int(mj.mjtObj.mjOBJ_GEOM)
        renderer.return_value.__enter__.return_value.render.side_effect = [
            rgb,
            depth,
            seg,
            rgb * 0,
            depth,
            seg,
            rgb,
            np.full_like(depth, np.nan),
            seg,
        ]
        with TemporaryDirectory() as directory:
            out = Path(directory)
            original = self.model.vis.global_.offwidth
            names = ["arm/wrist", "top", "lens"]
            result = camera.capture(self.model, self.data, names, 64, 48, [0], out)
            self.assertEqual(self.model.vis.global_.offwidth, original)
            self.assertTrue(result["arm/wrist"]["ok"])
            self.assertFalse(result["top"]["ok"])
            self.assertFalse(result["lens"]["depth"])
            self.assertTrue((out / "arm%2Fwrist.png").is_file())
            self.assertFalse(list(out.glob("*.npz")))
            with np.load(out / "truth/arm%2Fwrist.npz") as labels:
                np.testing.assert_array_equal(labels["depth_m"], depth)
                np.testing.assert_array_equal(labels["geom"], seg[..., 0])
            views = json.loads((out / "calibration.json").read_text())
            self.assertEqual(views["arm/wrist"]["time_s"], views["top"]["time_s"])
            self.assertEqual(json.loads((out / "truth/checks.json").read_text()), result)
            with self.assertRaises(FileExistsError):
                camera.capture(self.model, self.data, names, 64, 48, [0], out)
