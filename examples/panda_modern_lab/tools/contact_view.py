"""Recreate the recorded sample push pose for rendering only."""

from probe import reset, m, mj, R, json, contacts, Path
from mujoco_visual import snapshot
import sys, math, numpy as np

out = Path(sys.argv[1])
out.mkdir(exist_ok=True)
state = json.loads((R / "contact.json").read_text())
d = reset()
for k in ["qpos", "qvel", "ctrl"]:
    getattr(d, k)[:] = state[k]
mj.mj_forward(m, d)
assert any("finger" in a + b and "sample" in (a, b) for a, b, _ in contacts(d))
objects = [o for o in snapshot(m, d, out, {}) if o["body"] != "world"]


def cam(eye, target, fov):
    z = np.subtract(eye, target)
    z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1], z)
    x /= np.linalg.norm(x)
    top = 0.025 * math.tan(math.radians(fov * 0.5))
    return dict(
        eye=eye,
        target=target,
        up=np.cross(z, x).tolist(),
        near=0.025,
        far=20,
        ortho=False,
        top=top,
        bottom=-top,
    )


views = dict(
    contact=cam([0.39, -0.47, 1.093], [0.188, 0, 0.942], 26),
    push=cam([0.94, -1.72, 1.59], [0, 0, 1.105], 32),
)
(out / "job.json").write_text(
    json.dumps(
        dict(contact=True, objects=objects, views=views, width=1920, height=1200)
    )
)
