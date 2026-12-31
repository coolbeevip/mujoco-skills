"""Task acceptance tests on a small conveyor, inspection volume and driven door."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import mujoco as mj
import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "skills" / "mujoco" / "scripts"
sys.path.insert(0, str(SCRIPTS))
from mujoco_acceptance import validate  # noqa: E402
from mujoco_scene_check import check_end_effector_presence_for_manipulation  # noqa: E402


SCENE = """
<mujoco>
  <option timestep=".002"/>
  <worldbody>
    <geom name="belt" type="box" size=".4 .4 .1"/>
    <body name="stock" pos="0 0 .12">
      <freejoint name="root"/>
      <geom name="part" type="box" size=".02 .02 .02"/>
    </body>
    <site name="volume" type="box" pos=".1 0 .12" size=".031 .031 .021" euler="0 0 45"/>
    <site name="narrow" type="box" pos=".1 0 .12" size=".025 .025 .021" euler="0 0 45"/>
    <body pos="1 0 .2">
      <joint name="slide" type="slide" axis="1 0 0"/>
      <geom name="panel" type="box" size=".01 .1 .1"/>
    </body>
  </worldbody>
  <actuator><position name="drive" joint="slide" ctrlrange="0 .5" kp="300" kv="30"/></actuator>
  <keyframe><key name="ready"/></keyframe>
</mujoco>
"""


def transport_plan():
    return {
        "max_penetration_m": 0.002,
        "stages": [
            {
                "name": "advance",
                "steps": 500,
                "surfacevel": {"belt": [0.1, 0, 0]},
                "ctrl": {"drive": 0.4},
                "joint": {"slide": [0.399, 0.401]},
                "touch": [["part", "belt"]],
                "avoid": [["part", "panel"]],
                "dx": {"stock": [0.095, 0.105]},
                "speed": {"stock": [0.095, 0.105]},
            },
            {
                "name": "stop",
                "steps": 100,
                "surfacevel": {"belt": [0, 0, 0]},
                "dx": {"stock": [0, 0.005]},
                "speed": {"stock": [0, 0.001]},
                "inside": {"part": "volume"},
                "contact": [["belt", "part"]],
            },
        ],
    }


class AcceptanceTest(unittest.TestCase):
    def setUp(self):
        self.model = mj.MjModel.from_xml_string(SCENE)

    def test_drive_coast_and_door(self):
        r = validate(self.model, transport_plan(), "ready")
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["max_endpoint_delta"], 0.0)
        self.assertEqual(r["trials"][0], r["trials"][1])
        self.assertAlmostEqual(r["trials"][1][1]["end_s"], 1.2)
        self.assertFalse(self.model.flg_surfacevel)
        self.assertFalse(np.any(self.model.geom_surfacevel))

    def test_hold_and_refinements_keep_duration_and_inputs(self):
        plan = transport_plan()
        plan["timestep_divisors"] = [2, 4]
        plan["stages"].append({
            "name": "settled", "steps": 50,
            "hold": {"stock": {
                "max_span_m": .0001, "max_rms_speed_m_s": .001,
                "contact_fraction": {"belt": 1},
            }},
        })
        report = validate(self.model, plan, "ready")
        self.assertTrue(report["ok"], report)
        for divisor, result in zip([1, 2, 4], [report, *report["refinements"]]):
            self.assertEqual(result["timestep_s"], .002 / divisor)
            self.assertEqual(result["trials"][0], result["trials"][1])
            stage = result["trials"][0][-1]
            self.assertAlmostEqual(stage["end_s"], 1.3)
            probe = stage["checks"][0]
            self.assertEqual(probe["samples"], 50 * divisor + 1)
            self.assertEqual(probe["contacts"]["belt"]["fraction"], 1)
        self.assertEqual(self.model.opt.timestep, .002)
        self.assertEqual(plan["stages"][-1]["steps"], 50)

    def test_hold_detects_motion_despite_matching_endpoints(self):
        model = mj.MjModel.from_xml_string("""
        <mujoco>
          <option timestep=".002" gravity="0 0 0" integrator="RK4"/>
          <worldbody>
            <body name="slider">
              <joint type="slide" axis="1 0 0" stiffness="100"/>
              <geom size=".01" mass="1"/>
            </body>
          </worldbody>
          <keyframe><key name="start" qpos=".01"/></keyframe>
        </mujoco>""")
        stage = {
            "name": "period", "steps": 314, "dx": {"slider": [-1e-6, 1e-6]},
            "hold": {"slider": {"max_span_m": .001, "max_rms_speed_m_s": .01}},
        }
        report = validate(model, {"stages": [stage]}, "start")
        endpoint, hold = report["trials"][0][0]["checks"]
        self.assertTrue(endpoint["ok"])
        self.assertFalse(report["ok"])
        self.assertAlmostEqual(hold["span_xyz_m"][0], .02, places=6)
        self.assertAlmostEqual(hold["rms_speed_m_s"], .1 / np.sqrt(2), places=3)
        self.assertIsNone(mj.get_mjcb_control())

    def test_hold_needs_the_requested_contact(self):
        spec = {"max_span_m": 1, "max_rms_speed_m_s": 1, "contact_fraction": {"panel": .9}}
        stage = {"name": "missing", "steps": 10, "hold": {"stock": spec}}
        result = validate(self.model, {"stages": [stage]})
        self.assertFalse(result["ok"])
        self.assertEqual(result["trials"][0][0]["checks"][0]["contacts"]["panel"]["fraction"], 0)
        for field, value in (("contact_fraction", {"belt": 1.1}), ("max_span_m", -1),
                             ("max_rms_speed_m_s", float("nan"))):
            stage["hold"]["stock"] = {**spec, field: value}
            with self.assertRaises(ValueError):
                validate(self.model, {"stages": [stage]})

    def test_refinement_failure_fails_plan(self):
        model = mj.MjModel.from_xml_string("""
        <mujoco><option timestep=".002"/><worldbody>
          <body name="ball"><freejoint/><geom size=".01"/></body>
        </worldbody></mujoco>""")
        plan = {"stages": [{"name": "fall", "steps": 1, "dz": {"ball": [-4e-5, -3.8e-5]}}],
                "timestep_divisors": [2]}
        report = validate(model, plan)
        self.assertTrue(report["nominal_ok"])
        self.assertFalse(report["refinements"][0]["ok"])
        self.assertFalse(report["ok"])
        for bad in (2, [1], [2, 2], [2.5], [True]):
            with self.assertRaises(ValueError):
                validate(model, dict(plan, timestep_divisors=bad))

    def test_calibration_target_does_not_require_a_gripper(self):
        for name, expected in (("camera_cabinet", False), ("pick_station", True), ("ur5", True)):
            model = mj.MjModel.from_xml_string(f"""
            <mujoco><worldbody>
              <geom name="cube" type="box" size=".01 .01 .01"/>
              <body name="{name}"/>
            </worldbody></mujoco>""")
            issues = check_end_effector_presence_for_manipulation(mj, model)
            self.assertEqual(bool(issues), expected)

    def test_center_inside_corner_outside(self):
        plan = transport_plan()
        plan["stages"][1]["inside"] = {"part": "narrow"}
        r = validate(self.model, plan)
        self.assertFalse(r["ok"])
        failures = [c for c in r["trials"][0][1]["checks"] if not c["ok"]]
        self.assertEqual([f["metric"] for f in failures], ["inside"])
        self.assertLess(failures[0]["clearance_m"], -0.003)

    def test_contact_and_depth_failures(self):
        plan = {
            "max_penetration_m": 0,
            "stages": [
                {
                    "name": "check",
                    "steps": 100,
                    "avoid": [["belt", "part"]],
                    "touch": [["panel", "part"]],
                    "contact": [["panel", "part"]],
                }
            ],
        }
        r = validate(self.model, plan)
        self.assertFalse(r["ok"])
        self.assertEqual(
            {c["metric"] for c in r["trials"][0][0]["checks"] if not c["ok"]},
            {"avoid", "touch", "contact", "penetration"},
        )

    def test_brief_contact_in_final_step(self):
        model = mj.MjModel.from_xml_string("""
        <mujoco>
          <option timestep=".002" gravity="0 0 0"/>
          <worldbody>
            <geom name="plate" type="box" pos=".0022 0 0" size=".0003 .02 .02"/>
            <body>
              <joint type="slide" axis="1 0 0"/>
              <geom name="ball" type="sphere" size=".0003" mass=".01"/>
            </body>
          </worldbody>
          <keyframe><key name="launch" qvel="1"/></keyframe>
        </mujoco>""")
        pair = [["ball", "plate"]]
        plan = {"stages": [{"name": "cross", "steps": 2, "touch": pair, "contact": pair}]}
        stage = validate(model, plan, "launch")["trials"][0][0]
        self.assertAlmostEqual(stage["max_penetration_m"], 0.0004)
        self.assertEqual([c["metric"] for c in stage["checks"] if not c["ok"]], ["contact"])

    def test_rk4_contact_only_at_intermediate_evaluation(self):
        model = mj.MjModel.from_xml_string("""
        <mujoco>
          <option timestep=".002" gravity="0 0 0" integrator="RK4"/>
          <worldbody>
            <geom name="plate" type="box" size=".0003 .02 .02"/>
            <body>
              <joint type="slide" axis="1 0 0"/>
              <geom name="ball" size=".0003" mass=".01"/>
            </body>
          </worldbody>
          <keyframe><key name="launch" qpos="-.0011" qvel="1"/></keyframe>
        </mujoco>""")
        plan = {
            "max_penetration_m": 0.0001,
            "stages": [{"name": "cross", "steps": 1, "avoid": [["plate", "ball"]]}],
        }
        stage = validate(model, plan, "launch")["trials"][0][0]
        self.assertAlmostEqual(stage["max_penetration_m"], 0.0005)
        self.assertEqual(
            [c["metric"] for c in stage["checks"] if not c["ok"]], ["avoid", "penetration"]
        )
        self.assertIsNone(mj.get_mjcb_control())
        model.opt.disableflags = mj.mjtDisableBit.mjDSBL_ACTUATION
        with self.assertRaisesRegex(ValueError, "RK4"):
            validate(model, plan, "launch")
        self.assertIsNone(mj.get_mjcb_control())

    def test_reject_invalid_input(self):
        for invalid in [
            {"steps": 0},
            {"conatct": []},
            {"joint": {"root": [0, 1]}},
            {"surfacevel": {"belt": [float("nan"), 0, 0]}},
            {"ctrl": {"drive": 0.6}},
            {"ctrl": {"drive": True}},
            {"dx": {"stock": [1, 0]}},
            {"contact": [["part", "missing"]]},
            {"contact": [["part", 0]]},
            {"inside": {"part": 0}},
        ]:
            with self.subTest(invalid=invalid), self.assertRaises((ValueError, KeyError)):
                validate(self.model, {"stages": [{"name": "bad", "steps": 1, **invalid}]})

    def test_cli_from_outside_model_directory(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "cell.xml").write_text(SCENE)
            plan = transport_plan()
            plan["stages"][0]["dx"]["stock"] = [0.2, 0.3]
            (root / "plan.json").write_text(json.dumps(plan))
            args = [
                sys.executable,
                str(SCRIPTS / "mujoco_acceptance.py"),
                str(root / "cell.xml"),
                "--key",
                "ready",
                "--plan",
                str(root / "plan.json"),
                "--out",
                str(root / "result.json"),
            ]
            proc = subprocess.run(args, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1)
            report = json.loads((root / "result.json").read_text())
            self.assertFalse(report["ok"])
            self.assertFalse(report["trials"][0][0]["ok"])
            self.assertEqual(json.loads(proc.stdout), report)


if __name__ == "__main__":
    unittest.main()
