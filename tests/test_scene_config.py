"""Shared scene recipes preserve the physical model when changing quality."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/mujoco/scripts"))
from mujoco_scene_config import resolve_scene

SCRIPTS = Path(__file__).resolve().parents[1] / "skills/mujoco/scripts"


RECIPE = {
    "scene": {
        "timestep": 0.002,
        "part": {"mass": 0.05, "xyz": [0, 0, 0.1]},
    },
    "presets": {
        "trial": {
            "part": {
                "mass": {"uniform": [0.045, 0.055]},
                "xyz": [{"uniform": [-0.02, 0.02]}, 0, 0.1],
            }
        }
    },
}


class SceneConfigTest(unittest.TestCase):
    def test_seed_and_bounds(self):
        self.assertEqual(resolve_scene(RECIPE)["scene"], RECIPE["scene"])
        trial = resolve_scene(RECIPE, preset="trial", seed=12)
        reordered = json.loads(json.dumps(RECIPE, sort_keys=True))
        self.assertEqual(trial, resolve_scene(reordered, preset="trial", seed=12))
        self.assertNotEqual(trial["scene"], resolve_scene(RECIPE, preset="trial", seed=13)["scene"])
        for seed in range(32):
            scene = resolve_scene(RECIPE, preset="trial", seed=seed)["scene"]
            self.assertEqual(scene["timestep"], 0.002)
            self.assertTrue(0.045 <= scene["part"]["mass"] <= 0.055)
            self.assertTrue(-0.02 <= scene["part"]["xyz"][0] <= 0.02)
        self.assertEqual(RECIPE["scene"]["part"]["mass"], 0.05)

    def test_quality_changes_only_rendering(self):
        states = []
        for quality, shadow in [("low", 512), ("balanced", 2048), ("high", 4096)]:
            cfg = resolve_scene(RECIPE, preset="trial", seed=42, quality=quality)
            part = cfg["scene"]["part"]
            options = cfg["render"]["mjcf"]
            model = mujoco.MjModel.from_xml_string(f"""
                <mujoco>
                  <option timestep="{cfg["scene"]["timestep"]}"/>
                  <visual><quality shadowsize="{options["shadowsize"]}"
                                   offsamples="{options["offsamples"]}"/></visual>
                  <worldbody>
                    <geom type="plane" size="1 1 .1"/>
                    <body pos="{" ".join(map(str, part["xyz"]))}">
                      <freejoint/><geom size=".02" mass="{part["mass"]}"/>
                    </body>
                  </worldbody>
                </mujoco>""")
            self.assertEqual(model.vis.quality.shadowsize, shadow)
            data = mujoco.MjData(model)
            mujoco.mj_step(model, data, nstep=150)
            self.assertGreater(data.ncon, 0)
            states.append((cfg["scene"], np.r_[data.qpos, data.qvel, model.body_mass]))
        for scene, state in states[1:]:
            self.assertEqual(scene, states[0][0])
            np.testing.assert_array_equal(state, states[0][1])

    def test_invalid_parameters(self):
        for bounds in ([3, 2], [0], [False, 2], [0, float("inf")], "1,2"):
            with self.subTest(bounds=bounds), self.assertRaisesRegex(ValueError, "scene.mass"):
                resolve_scene({"scene": {"mass": {"uniform": bounds}}})
        for params in ({"preset": "missing"}, {"quality": "invalid"}, {"seed": -1}):
            with self.assertRaises(ValueError):
                resolve_scene(RECIPE, **params)
        with self.assertRaisesRegex(ValueError, "Unknown preset field"):
            resolve_scene({"scene": {"mass": 1}, "presets": {"default": {"mas": 2}}})

    def test_cli_resolves_once(self):
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder) / "recipe.json"
            source.write_text(json.dumps(RECIPE))
            target = Path(folder) / "resolved.json"
            command = [
                sys.executable,
                str(SCRIPTS / "mujoco_scene_config.py"),
                str(source),
                "--preset",
                "trial",
                "--seed",
                "7",
                "--quality",
                "low",
                "--out",
                str(target),
            ]
            subprocess.run(command, check=True)
            expected = resolve_scene(RECIPE, preset="trial", seed=7, quality="low")
            self.assertEqual(json.loads(target.read_text()), expected)
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
