"""Test the sensor clock with a headless renderer double."""

from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/mujoco/scripts"))
import mujoco_sensor_scheduler as sensors


class SensorTests(unittest.TestCase):
    def setUp(self):
        self.model = mj.MjModel.from_xml_string("""
            <mujoco><option timestep=".002"/><worldbody>
              <camera name="fixed"/>
              <body><joint type="slide" axis="1 0 0"/><geom size=".1"/>
                <camera name="eye"/>
              </body>
            </worldbody></mujoco>""")
        self.data = mj.MjData(self.model)
        self.data.qvel[0] = 1
        renderer = patch.object(sensors, "make_renderer")
        self.make = renderer.start()
        self.addCleanup(renderer.stop)
        self.renderer = self.make.return_value
        self.renderer.render.return_value = np.zeros((1, 1, 2), dtype=np.int32)

    def test_sampling_follows_simulation_and_preserves_physics(self):
        cameras = {"eye": {"fps": 30}, "fixed": {"fps": 20}}
        stamps = {name: [] for name in cameras}
        d = self.data
        reference = mj.MjData(self.model)
        reference.qvel[:] = d.qvel
        with sensors.CameraScheduler(self.model, cameras) as scheduler:
            for _ in range(500):
                for name, frame in scheduler.sample(d).items():
                    stamps[name].append(frame["time_s"])
                    self.assertIs(frame, scheduler.latest[name])
                    self.assertAlmostEqual(scheduler.scratch.cam_xpos[1, 0], d.qpos[0])
                self.assertEqual(scheduler.sample(d), {})
                mj.mj_step(self.model, d)
            self.assertEqual(self.renderer.render.call_count, 50)
        mj.mj_step(self.model, reference, nstep=500)
        np.testing.assert_array_equal(d.qpos, reference.qpos)
        np.testing.assert_array_equal(d.qvel, reference.qvel)
        for name, hz in (("eye", 30), ("fixed", 20)):
            delays = np.array(stamps[name]) - np.arange(hz) / hz
            self.assertTrue(np.all((delays >= -1e-12) & (delays < 0.002)))
        self.renderer.close.assert_called_once()

    def test_channels_missed_intervals_and_reset(self):
        spec = {"eye": dict(fps=20, rgb=False, depth=True, segmentation=True)}
        with sensors.CameraScheduler(self.model, spec) as scheduler:
            d = self.data
            frame = scheduler.sample(d)["eye"]
            self.assertEqual(set(frame), {"time_s", "depth_m", "geom", "body"})
            d.time = 4
            self.assertEqual(scheduler.sample(d)["eye"]["time_s"], 4)
            self.assertEqual(self.renderer.render.call_count, 4)
            d.time = 0
            with self.assertRaises(ValueError):
                scheduler.sample(d)
            scheduler.reset()
            self.assertFalse(scheduler.latest)
            self.assertIn("eye", scheduler.sample(d))

    def test_headless_and_invalid_settings(self):
        with sensors.CameraScheduler(self.model, {}) as scheduler:
            self.assertEqual(scheduler.sample(self.data), {})
        self.make.assert_not_called()
        for spec in (
            dict(fps=0),
            dict(fps=501),
            dict(fps=10, rgb=False),
            dict(fps=float("nan")),
            dict(fps=25, extra=True),
        ):
            with self.assertRaises(ValueError):
                sensors.CameraScheduler(self.model, {"eye": spec})
