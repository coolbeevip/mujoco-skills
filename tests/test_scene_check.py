"""A free workpiece beside an arm must never be evaluated as a standing robot."""

from pathlib import Path
import sys
import unittest

import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/mujoco/scripts"))
from mujoco_scene_check import humanoid_root_body_id


class StandingCheck(unittest.TestCase):
    def test_gripper_and_stock(self):
        model = mujoco.MjModel.from_xml_string("""
            <mujoco><worldbody>
              <body name="shoulder_link"><body name="left_pad"/></body>
              <body name="stock"><freejoint/><geom size=".02"/></body>
            </worldbody></mujoco>
        """)
        self.assertIsNone(humanoid_root_body_id(mujoco, model))

    def test_humanoid_after_stock(self):
        model = mujoco.MjModel.from_xml_string("""
            <mujoco><worldbody>
              <body name="stock"><freejoint/><geom size=".02"/></body>
              <body name="walker"><freejoint/><geom size=".1"/>
                <body name="left_knee"/><body name="right_ankle"/>
              </body>
            </worldbody></mujoco>
        """)
        self.assertEqual(humanoid_root_body_id(mujoco, model), model.body("walker").id)
