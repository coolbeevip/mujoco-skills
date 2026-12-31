"""Deterministic integration-state replay and geometry exchange without a graphics context."""

import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "skills/mujoco/scripts"
sys.path.insert(0, str(SCRIPTS))
import mujoco_record as record  # noqa: E402
from mujoco_replay import apply_equipment, frames, read_episode, restore_frame  # noqa: E402
from mujoco_blender_sync import export_sequence  # noqa: E402


XML = """
<mujoco>
  <asset>
    <material name="off" rgba=".2 .2 .2 1"/>
    <material name="on" rgba="1 .1 .1 1" emission=".5"/>
  </asset>
  <worldbody>
    <geom name="belt" type="box" pos="0 0 -.1" size="1 1 .1"/>
    <geom name="proxy" type="sphere" pos="2 0 0" size=".2" group="3"/>
    <body name="carriage" pos="0 0 .6">
      <joint name="slide" type="slide" axis="1 0 0"/>
      <geom name="lamp" type="box" size=".1 .1 .1" material="off"/>
      <camera name="wrist" pos="0 0 .3"/>
    </body>
  </worldbody>
  <actuator><motor joint="slide" name="drive"/></actuator>
  <keyframe><key name="start" qvel=".5"/></keyframe>
</mujoco>
"""


class ReplayTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.scene = self.root / "model.xml"
        self.scene.write_text(XML)
        self.output = self.root / "recording.jsonl"
        self.model = mj.MjModel.from_xml_path(str(self.scene))
        self.data = mj.MjData(self.model)

    def sequence(self, **kwargs):
        return frames(self.model, self.data, self.output, scene=self.scene, **kwargs)

    def record_trial(self):
        m, d = self.model, self.data
        d.qvel[0] = 0.5
        lamp = m.geom("lamp").id
        m.geom_matid[lamp] = m.material("on").id
        m.geom_sameframe[lamp] = 0
        m.geom_quat[lamp] = [0, 0, 0, 1]
        m.geom_rgba[0] = [0.1, 0.7, 0.4, 1]
        m.flg_surfacevel = True
        m.geom_surfacevel[0, 0] = 0.18
        d.ctrl[0] = 1.0
        expected = []
        with record.Recorder(self.scene, m, self.output) as recorder:
            for i in range(4):
                if i == 2:
                    m.geom_matid[lamp] = m.material("off").id
                    m.geom_quat[lamp] = [1, 0, 0, 0]
                    m.geom_surfacevel[:] = 0
                    d.ctrl[0] = 0.0
                mj.mj_forward(m, d)
                expected.append(self.state())
                recorder.capture(d)
                mj.mj_step(m, d, nstep=5)
        return expected

    def state(self):
        m, d = self.model, self.data
        state = np.empty(mj.mj_stateSize(m, record.SPEC))
        mj.mj_getState(m, d, state, record.SPEC)
        return np.concatenate(
            [
                a.ravel()
                for a in (
                    state,
                    d.geom_xpos,
                    d.geom_xmat,
                    d.cam_xpos,
                    m.geom_matid,
                    m.geom_rgba,
                    m.geom_surfacevel,
                    m.geom_sameframe,
                )
            ]
        )

    def test_equipment_controls_and_camera_replay_without_stepping(self):
        expected = self.record_trial()
        with patch.object(mj, "mj_step", side_effect=AssertionError("stepped during replay")):
            actual = [self.state() for _ in self.sequence()]
            np.testing.assert_array_equal(actual, expected)
            for i in (3, 0, 2):
                restore_frame(self.model, self.data, self.output, i, scene=self.scene)
                np.testing.assert_array_equal(self.state(), expected[i])
        self.assertEqual(list(self.sequence(stride=2)), [0, 2])
        with self.assertRaises(IndexError):
            list(self.sequence(frame=4))

    def test_blender_exchange_uses_world_poses_and_material_changes(self):
        # MuJoCo clamps these groups to 0 and 5 when rendering.
        self.model.geom_group[:2] = [-1, 100]
        self.record_trial()
        objects = export_sequence(
            self.model, self.data, self.sequence(), self.root, ["wrist"], 320, 180, [0], {}
        )
        self.assertEqual([item["name"] for item in objects], ["belt", "lamp"])
        self.assertEqual(objects[1]["material"], "on")
        entries = list(map(json.loads, (self.root / "frames.jsonl").read_text().splitlines()))
        self.assertEqual(entries[2]["materials"][0]["material"], "off")
        self.assertEqual(entries[2]["poses"][0][0], objects[1]["id"])
        self.assertGreater(entries[3]["cameras"][0]["position_m"][0], 0.0)
        for entry in entries[1:]:
            self.assertEqual(
                entry["poses"][0][1][:3], [entry["cameras"][0]["position_m"][0], 0.0, 0.6]
            )

    def test_compiled_texture_roles_survive_exchange(self):
        model = mj.MjModel.from_xml_string("""
            <mujoco>
              <asset>
                <texture name="weave" type="2d" builtin="checker"
                         width="8" height="8" rgb1=".2 .4 .6" rgb2=".9 .8 .7"/>
                <material name="coat" texuniform="true" texrepeat="2 3">
                  <layer role="rgb" texture="weave"/>
                  <layer role="roughness" texture="weave"/>
                  <layer role="normal" texture="weave"/>
                  <layer role="metallic" texture="weave"/>
                </material>
              </asset>
              <worldbody>
                <geom type="box" size=".1 .1 .1" material="coat"/>
                <camera name="overview" pos="0 0 1"/>
              </worldbody>
            </mujoco>""")
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        (item,) = export_sequence(model, data, [0], self.root, ["overview"], 64, 48, [0], {})
        self.assertEqual(set(item["maps"]), {"color", "roughness", "normal", "metallic"})
        self.assertTrue(item["uniform"])
        self.assertEqual(item["repeat"], [2, 3])
        self.assertEqual(len(set(item["maps"].values())), 4)
        for path in item["maps"].values():
            self.assertTrue(Path(path).read_bytes().startswith(b"\x89PNG"))

    def test_corruption_and_same_size_scene_swap(self):
        self.record_trial()
        self.scene.write_text(XML.replace(".5", ".4"))
        with self.assertRaisesRegex(ValueError, "does not match"):
            list(self.sequence())
        self.scene.write_text(XML)
        original = self.output.read_bytes()
        for changed in (
            original.replace(b'"time_s":0.0', b'"time_s":9.0', 1),
            original[: original.rfind(b'{"frames"')],
        ):
            self.output.write_bytes(changed)
            with self.assertRaisesRegex(ValueError, "corrupt"):
                list(self.sequence(frame=0))

    def test_failed_run_does_not_publish_or_replace(self):
        with self.assertRaisesRegex(ValueError, "strictly increase"):
            with record.Recorder(self.scene, self.model, self.output) as recorder:
                recorder.capture(self.data)
                recorder.capture(self.data)
        self.assertFalse(self.output.exists())
        self.output.write_text("keep")
        with self.assertRaises(FileExistsError):
            with record.Recorder(self.scene, self.model, self.output):
                pass
        self.assertEqual(self.output.read_text(), "keep")

    def test_seeded_initial_state_and_legacy_stream(self):
        metadata = {"randomization": {"speed": 0.5}}
        self.data.qvel[0] = metadata["randomization"]["speed"]
        with record.Recorder(self.scene, self.model, self.output, seed=0, metadata=metadata) as run:
            metadata["randomization"]["speed"] = 3
            run.capture(self.data)
        episode = read_episode(self.model, self.output, scene=self.scene)
        self.assertEqual(episode["seed"], 0)
        self.assertEqual(episode["randomization"]["speed"], 0.5)
        mj.mj_step(self.model, self.data, nstep=10)
        expected = self.data.qpos.copy()
        restore_frame(self.model, self.data, self.output, 0, scene=self.scene)
        mj.mj_step(self.model, self.data, nstep=10)
        np.testing.assert_array_equal(self.data.qpos, expected)
        header, frame, _ = self.output.read_bytes().splitlines(keepends=True)
        old = json.loads(frame)
        del old["episode"]
        content = header + json.dumps(old).encode() + b"\n"
        footer = dict(frames=1, sha256=hashlib.sha256(content).hexdigest())
        self.output.write_bytes(content + json.dumps(footer).encode() + b"\n")
        self.assertIsNone(read_episode(self.model, self.output, scene=self.scene))
        self.assertEqual(list(self.sequence()), [0])

    def test_bad_metadata(self):
        for metadata in ({"seed": 1}, {"test": float("nan")}, []):
            with self.assertRaises(ValueError):
                record.episode_metadata(metadata=metadata)

    def test_equipment_changes_reject_out_of_range_references(self):
        base = record.baseline(self.scene)
        for changes in (
            {"geom_matid": [[2], [2]]},
            {"geom_matid": [[-1], [0]]},
            {"geom_sameframe": [[0], [8]]},
            {"body_mass": [[1], [1]]},
        ):
            with self.assertRaises(ValueError):
                apply_equipment(self.model, base, changes, False)

    def test_cli_applies_stage_controls_and_retains_final_partial_interval(self):
        plan = self.root / "plan.json"
        plan.write_text(
            json.dumps(
                {
                    "stages": [
                        dict(name="drive", steps=10, ctrl={"drive": 1}),
                        dict(name="idle", steps=5, ctrl={"drive": 0}),
                    ]
                }
            )
        )
        with patch.object(
            sys,
            "argv",
            [
                "mujoco_record.py",
                str(self.scene),
                "--key",
                "start",
                "--seed",
                "42",
                "--stride",
                "10",
                "--plan",
                str(plan),
                "--out",
                str(self.output),
            ],
        ):
            record.main()
        self.assertEqual(
            read_episode(self.model, self.output, scene=self.scene),
            {"seed": 42, "keyframe": "start"},
        )
        result = [(self.data.time, self.data.ctrl[0]) for _ in self.sequence()]
        np.testing.assert_allclose(result, [(0, 1), (0.02, 0), (0.03, 0)])
