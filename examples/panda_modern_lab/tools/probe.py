"""Physical interaction regression. All motion after initialization uses actuator inputs."""

from pathlib import Path
import json
import numpy as np
import mujoco as mj
from scipy.optimize import least_squares

R = Path(__file__).resolve().parents[1]
m = mj.MjModel.from_xml_path(str(R / "scene.xml"))


def reset():
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key("ready").id)
    mj.mj_forward(m, d)
    return d


def name(i):
    return m.geom(i).name or m.body(m.geom_bodyid[i]).name


def contacts(d):
    return [(name(c.geom1), name(c.geom2), c.dist) for c in d.contact]


def step(d):
    mj.mj_step(m, d)
    assert (
        np.isfinite(d.qpos).all()
        and np.isfinite(d.qvel).all()
        and not d.warning.number.any()
    )


gains = m.actuator_gainprm[:7, 0]


def solve(x, z):
    tmp = reset()

    def arm(t):
        a, b = t
        return np.array([0, a, 0, b, 0, a - b, np.pi / 4])

    def err(t):
        tmp.qpos[:7] = arm(t)
        mj.mj_forward(m, tmp)
        return tmp.site("tcp").xpos[[0, 2]] - [x, z]

    opt = least_squares(
        err, [0.05, -2.4], bounds=([-1.762, -3.071], [1.762, -0.070]), gtol=1e-11
    )
    assert np.linalg.norm(err(opt.x)) < 0.0001
    return arm(opt.x)


def push(record=None):
    d = reset()
    start = d.qpos[9:12].copy()
    touched = set()
    deepest = 0
    maxdist = 0
    witness = None
    total = 0
    for target, n in [
        (solve(0.078, 0.883), 1100),
        (solve(0.225, 0.883), 1450),
        (solve(0.225, 1.16), 600),
    ]:
        initial = d.ctrl[:7].copy() - d.qfrc_bias[:7] / gains
        for j in range(n):
            u = min(1, (j + 1) / (0.85 * n))
            u = u * u * (3 - 2 * u)
            d.ctrl[:7] = initial + (target - initial) * u + d.qfrc_bias[:7] / gains
            d.ctrl[7] = 64.0
            assert np.all(d.ctrl >= m.actuator_ctrlrange[:, 0]) and np.all(
                d.ctrl <= m.actuator_ctrlrange[:, 1]
            )
            step(d)
            total += 1
            for a, b, dist in contacts(d):
                touched.add(tuple(sorted([a, b])))
                deepest = min(deepest, dist)
                if "sample" not in (a, b):
                    raise RuntimeError(("unintended contact", j, a, b, dist))
            if (
                total >= 1870
                and witness is None
                and any("finger" in a + b for a, b, _ in contacts(d))
            ):
                witness = dict(
                    step=total,
                    qpos=d.qpos.tolist(),
                    qvel=d.qvel.tolist(),
                    ctrl=d.ctrl.tolist(),
                )
            maxdist = max(maxdist, abs(float(d.qpos[10])))
        print("tcp", d.site("tcp").xpos, "sample", d.qpos[9:12])
    print(touched, deepest)
    assert any("finger" in a + b for a, b in touched) and d.qpos[9] - start[0] > 0.06
    assert abs(d.qpos[11] - 0.885) < 0.001 and deepest > -0.002 and maxdist < 0.04
    assert witness
    if record is not None:
        record.write_text(json.dumps(witness, indent=2))
    return dict(
        contact_frame=witness["step"],
        steps=3150,
        contacts=sorted(touched),
        penetration_mm=-deepest * 1000,
        displacement_mm=(d.qpos[9] - start[0]) * 1000,
        final_xyz=d.qpos[9:12].tolist(),
    )


if __name__ == "__main__":
    print(push())
