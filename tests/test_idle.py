"""Exercise the idle gate and collision audit without rendering."""

import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import mujoco as mj

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/mujoco/scripts"))
from mujoco_idle import run_idle
from blender_to_mjcf import proxy_size
import mujoco_scene_check as check


def scene(joint, extras=""):
    model = mj.MjModel.from_xml_string(f"""
        <mujoco><option timestep=".002"/><worldbody>
          <geom name="floor" type="plane" size="1 1 .1"/>
          <body name="payload" pos="0 0 .6">{joint}
            <geom name="weight" type="box" size=".05 .05 .05"/>
          </body>
        </worldbody>{extras}</mujoco>""")
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return model, data


class IdleTests(unittest.TestCase):
    def test_primitive_proxy_outer_dimensions(self):
        self.assertEqual(proxy_size("box", (1, 2, 3), "box"), (1, 2, 3))
        self.assertEqual(proxy_size("sphere", (1, 1, 1), "ball"), (1,))
        self.assertEqual(proxy_size("cylinder", (1, 1, 3), "pipe"), (1, 3))
        self.assertEqual(proxy_size("capsule", (1, 1, 3), "rod"), (1, 2))
        for kind, half in (("capsule", (1, 1, 1)), ("sphere", (1, 1, 2)), ("cylinder", (1, 2, 3))):
            with self.assertRaises(ValueError):
                proxy_size(kind, half, "invalid")

    def test_slide_falls_during_settling(self):
        m, d = scene('<joint name="slide" type="slide" axis="0 0 1"/>')
        result = run_idle(m, d, 0.5, settle=0.5, config={"support": [["weight", "floor"]]})
        self.assertEqual(result["steps"], 500)
        self.assertGreater(result["measurements"][0]["peak"], 0.55)
        self.assertEqual(len(result["failures"]), 1)
        self.assertIn("slide peak", result["failures"][0])

    def test_free_joint_returns_to_start(self):
        m, d = scene('<freejoint name="jump"/>')
        d.qvel[2] = 9.81 * 0.602 / 2
        result = run_idle(m, d, 0.6, settle=0)
        self.assertAlmostEqual(d.qpos[2], 0.6)
        self.assertGreater(result["measurements"][0]["peak"], 0.44)
        self.assertTrue(result["failures"])

    def test_rotation_and_per_joint_limits(self):
        for kind in ("ball", "hinge"):
            m, d = scene(f'<joint name="spin" type="{kind}"/>')
            d.qvel[-1] = 1
            config = {"joints": {"spin": {"drift_deg": 1}}}
            result = run_idle(m, d, 0.1, settle=0, config=config)
            self.assertIn("spin drift", result["failures"][0])
            self.assertAlmostEqual(result["measurements"][0]["max_speed"], 57.29578, places=4)

    def test_expected_motion_still_checks_support(self):
        m, d = scene('<freejoint name="jump"/>')
        config = {
            "joints": {"jump": {"expected_motion": "Falling test"}},
            "support": [["floor", "weight"]],
        }
        result = run_idle(m, d, 0.5, settle=0, config=config)
        self.assertEqual(len(result["failures"]), 1)
        self.assertIn("Missing support", result["failures"][0])

    def test_invalid_configuration(self):
        m, d = scene('<freejoint name="jump"/>')
        for config in (
            {"limits": {"peak_m": -1}},
            {"joints": {"jump": {"drift": 1}}},
            {"joints": {"jump": {"expected_motion": True}}},
            {"max_penetration_m": float("nan")},
        ):
            with self.assertRaises(ValueError):
                run_idle(m, d, 1, config=config)

    def test_static_scene_and_furniture(self):
        m = mj.MjModel.from_xml_string("""
            <mujoco><worldbody><geom name="sofa.arm" size=".2"/>
            <geom name="block.0" size=".03"/></worldbody></mujoco>""")
        self.assertFalse(check.scene_has_manipulation_semantics(mj, m))
        self.assertFalse(run_idle(m, mj.MjData(m), 0.01)["failures"])

    def test_mesh_pair_and_inferred_inertia(self):
        spec = mj.MjSpec.from_string("""
            <mujoco>
              <asset><mesh name="tet" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/></asset>
              <worldbody>
                <geom name="floor" type="plane" size="1 1 .1"/>
                <body name="part"><freejoint/>
                  <geom name="paired" type="mesh" mesh="tet" contype="0" conaffinity="0"/>
                  <geom name="extra" size=".2" contype="0" conaffinity="0"/>
                  <geom name="decor" size=".2" density="0" contype="0" conaffinity="0"/>
                </body>
              </worldbody>
              <contact><pair geom1="paired" geom2="floor"/></contact>
            </mujoco>""")
        report = check.collision_inventory(mj, spec.compile(), spec)
        self.assertEqual(report["inertia_review"], [{"body": "part", "geom": "extra"}])
        self.assertTrue(report["collision_meshes"][0]["explicit_pair"])

    def test_cli_key_controls_and_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            xml = Path(tmp) / "scene.xml"
            report = Path(tmp) / "idle.json"
            xml.write_text("""
                <mujoco><worldbody><body><joint name="servo"/>
                <geom size=".05"/></body></worldbody>
                <actuator><position joint="servo" kp="2"/></actuator>
                <keyframe><key name="ready" qpos=".7" ctrl=".7"/></keyframe></mujoco>""")
            with patch.object(
                sys,
                "argv",
                [
                    "check",
                    str(xml),
                    "--key",
                    "ready",
                    "--idle-seconds",
                    ".1",
                    "--report",
                    str(report),
                ],
            ):
                self.assertEqual(check.main(), 0)
            self.assertEqual(json.loads(report.read_text())["idle"]["measurements"][0]["peak"], 0)
