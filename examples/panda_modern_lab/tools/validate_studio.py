"""Run the same collision checks on the Studio variant. Keep training files untouched."""
import json
import sys
from pathlib import Path
import runpy

import numpy as np
import probe

root = Path(__file__).resolve().parents[1]
if len(sys.argv) != 1:
    raise SystemExit("Run without arguments")
physics = probe.m
studio = probe.mj.MjModel.from_xml_path(str(root / "scene.studio.xml"))
assert studio.ntex == 6
for attribute in ("body_mass", "body_inertia", "jnt_range", "actuator_ctrlrange",
                  "actuator_trnid", "key_qpos", "key_ctrl", "dof_damping"):
    np.testing.assert_array_equal(getattr(physics, attribute), getattr(studio, attribute))
for model in (physics, studio):
    assert model.opt.timestep == physics.opt.timestep
    assert not any(g for i in range(model.ngeom) if (g := model.geom(i)).name.startswith("detail_finish_")
                   and (g.contype[0] or g.conaffinity[0]))
probe.m = studio
evidence = runpy.run_path(str(root / "tools/validate.py"))["evidence"]
baseline = json.loads((root / "validation.json").read_text())
for key in ("support", "approach", "push"):
    assert json.loads(json.dumps(evidence[key])) == baseline[key], key
print("Studio contact checks match the recorded scene.xml results.")
