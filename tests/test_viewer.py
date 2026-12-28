"""Headless checks for the interactive service. Run under either supported runtime."""

import importlib.util
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/mujoco/scripts"))
import env_bootstrap
import mujoco_viewer


class BackendTest(unittest.TestCase):
    @patch.dict(os.environ, {}, clear=True)
    @patch.object(env_bootstrap, "studio_candidates", return_value=[])
    def test_selection(self, candidates):
        self.assertEqual(env_bootstrap.select_viewer("classic"), "classic")
        candidates.assert_not_called()
        with self.assertRaises(RuntimeError):
            env_bootstrap.select_viewer("studio")
        with patch("sys.stderr") as stderr:
            self.assertEqual(env_bootstrap.select_viewer("auto"), "classic")
            stderr.write.assert_called()
        with patch.dict(os.environ, MUJOCO_STUDIO_PYTHON="/missing"):
            with self.assertRaises(RuntimeError):
                env_bootstrap.select_viewer("auto")


class ViewerTest(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_string("""
            <mujoco>
              <worldbody><body><joint name="hinge"/><geom size=".05"/></body></worldbody>
              <actuator><motor name="rotate" joint="hinge" ctrlrange="-1 1"/></actuator>
              <keyframe><key name="ready" ctrl=".25"/></keyframe>
            </mujoco>
        """)
        self.data = mujoco.MjData(self.model)
        self.studio = None

    def request(self, command, **kwargs):
        return mujoco_viewer.handle_command(
            dict(command=command, **kwargs),
            Path("scene.xml"),
            Path("test.sock"),
            self.model,
            self.data,
            initial_key_id=0,
            studio=self.studio,
        )["result"]

    def test_invalid_batch_is_atomic(self):
        for invalid in (
            dict(actuator="missing", value=0),
            dict(actuator=0, value=float("nan")),
        ):
            with self.assertRaises((ValueError, KeyError)):
                self.request(
                    "set_batch", assignments=[dict(actuator=0, value=0.5), invalid]
                )
            self.assertEqual(self.request("ctrl")["ctrl"], [0])

    def test_classic(self):
        self.assertEqual(self.request("info")["backend"], "classic")
        self.assertEqual(self.request("set", actuator="rotate", value=7)["value"], 1)
        self.assertEqual(self.request("reset")["ctrl"], [0.25])
        with self.assertRaises(ValueError):
            self.request("pause")

    @unittest.skipUnless(importlib.util.find_spec("mujoco.studio"), "requires Studio 4")
    def test_studio_commands(self):
        from studio_viewer import StudioSession, launch_thread, viewer_handle

        self.studio = StudioSession()
        viewer, simulator = launch_thread.make_thread_endpoints()
        self.addCleanup(viewer.close)
        with viewer_handle.ViewerHandle(
            simulator, sim_plugins=[self.studio.clock]
        ) as handle:
            self.studio.handle = handle
            handle.set_model(self.model, data=self.data)
            self.assertTrue(self.request("pause")["paused"])
            self.request("set", actuator="rotate", value=0.1)
            state = self.request("step", count=60)
            self.assertAlmostEqual(
                state["simulation_time"], self.model.opt.timestep * 60
            )
            self.assertNotEqual(self.data.qpos[0], 0)
            self.assertTrue(self.request("info")["paused"])
            self.assertEqual(self.request("reset")["ctrl"], [0.25])
            self.assertEqual(self.data.time, 0)
            self.assertFalse(self.request("resume")["paused"])


if __name__ == "__main__":
    unittest.main()
