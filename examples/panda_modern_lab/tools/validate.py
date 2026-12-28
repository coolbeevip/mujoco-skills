"""Recheck the packaged lab offline. No renderer or viewer is started."""

import hashlib, json, sys
import numpy as np
from probe import R, m, mj, reset, step, contacts, solve, gains, push


def verify(ok, why):
    if not ok:
        raise RuntimeError(why)


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


for folder in ("materials/wood", "materials/concrete", "panda"):
    src = R / folder
    for filename, h in json.loads((src / "source.json").read_text())["sha256"].items():
        verify(digest(src / filename) == h, filename)
files = [
    R / "scene.xml",
    R / "robot.xml",
    *sorted((R / "environment").glob("*")),
    *sorted((R / "panda/assets").glob("*")),
]
files.extend(p for p in sorted((R / "materials").rglob("*")) if p.is_file())
hashes = {p.relative_to(R).as_posix(): digest(p) for p in files if p.name != ".DS_Store"}
contract = R / "training_contract.json"
refresh = "--record" in sys.argv
if not refresh:
    verify(
        json.loads(contract.read_text())["model"]["hashes"] == hashes,
        "Model dependency changed",
    )
assert m.nq == 16 and m.nv == 15 and m.nu == 8
for name in [
    "bed_collision",
    "top_collision",
    "floor_collision",
    "tray_side_collision",
    "rear_wall_collision",
]:
    assert m.geom(name).contype[0] == 1
assert not m.geom("bed").contype[0] and not m.geom("bed").conaffinity[0]
assert not reset().ncon
for name in ["tcp", "left_finger_tip", "right_finger_tip"]:
    assert m.site(name).id >= 0
for name in ["hero", "overview", "bench", "room", "plan", "detail"]:
    assert m.camera(name).id >= 0


def baseline():
    d = reset()
    series = []
    for i in range(800):
        d.ctrl[:] = m.key("ready").ctrl
        j = (i - 320) // 60
        if 0 <= j < 8:
            d.ctrl[j] += -30 if j == 7 else 0.01
        step(d)
        assert all(
            set((a, b)) == {"bed_collision", "sample"} for a, b, _ in contacts(d)
        )
        assert abs(d.qpos[11] - 0.885) < 0.0005
        series.append(np.r_[d.qpos, d.qvel])
    return np.array(series)


s = baseline()
delta = float(abs(s - baseline()).max())
assert delta <= 1e-10


# Different start states for isolated contact tests, set only before integration.
def support(x, y, surface, expected):
    d = reset()
    d.qpos[9:12] = [x, y, surface + 0.086]
    mj.mj_forward(m, d)
    assert d.ncon == 0
    first = None
    for i in range(500):
        step(d)
        for a, b, dist in contacts(d):
            assert {a, b} == {expected, "sample"}, (a, b)
            if first is None:
                first = i + 1
    assert first and abs(d.qpos[11] - surface - 0.025) < 0.0005
    return dict(
        pair=[expected, "sample"],
        first_step=first,
        steps=500,
        final_center_z_m=d.qpos[11],
    )


def tabletop():
    d = reset()
    start = d.ctrl[:7].copy()
    target = solve(0.0, 0.865)
    for i in range(1650):
        u = min(i / 1500, 1)
        u = u * u * (3 - 2 * u)
        d.ctrl[:7] = start + (target - start) * u + d.qfrc_bias[:7] / gains
        assert (
            (d.ctrl >= m.actuator_ctrlrange[:, 0])
            & (d.ctrl <= m.actuator_ctrlrange[:, 1])
        ).all()
        step(d)
        matches = set()
        for a, b, dist in contacts(d):
            assert "bed_collision" in (a, b) and (
                "sample" in (a, b) or "finger" in a + b
            )
            if "finger" in a + b:
                matches.add(b if a == "bed_collision" else a)
        if matches:
            assert any(x.startswith("left") for x in matches) and any(
                x.startswith("right") for x in matches
            )
            return dict(first_step=i + 1, bed_contacts=sorted(matches))
    raise RuntimeError("No fingertip / bed contact")


evidence = dict(
    command="python3 tools/validate.py",
    mujoco=mj.__version__,
    backend="native CPU",
    seed=None,
    initial_contacts=0,
    baseline_steps=800,
    repetitions=2,
    atol=1e-10,
    observed_max_abs_error=delta,
    support=[
        support(0.32, -0.21, 0.86, "bed_collision"),
        support(1.22, -0.66, 0, "floor_collision"),
    ],
    approach=tabletop(),
    push=push(R / "contact.json" if refresh else None),
)
print(json.dumps(evidence, indent=2))
if refresh:
    names = lambda obj, n: [obj(i).name for i in range(n)]
    ready = m.key("ready")
    cfg = dict(
        schema_version=1,
        readiness="scene foundation",
        model=dict(
            path="scene.xml",
            hashes=hashes,
            mujoco=mj.__version__,
            source="panda/source.json",
            license="panda/LICENSE",
            asset_sources=[
                "materials/wood/source.json",
                "materials/concrete/source.json",
            ],
        ),
        physics=dict(
            dt_s=m.opt.timestep,
            integrator=mj.mjtIntegrator(m.opt.integrator).name,
            solver=mj.mjtSolver(m.opt.solver).name,
            gravity=m.opt.gravity.tolist(),
            units="m, kg, s, radians, world Z up, wxyz quaternion",
            approximation="Open front and roof. Static oriented boxes exclude trim, displays and cosmetic details. Only original link0 / link1 exclusion. Sample uses priority 1, solref 0.006 1, solimp 0.97 0.99 0.001 to limit indentation.",
        ),
        initialization=dict(
            key="ready",
            qpos=ready.qpos.tolist(),
            qvel=ready.qvel.tolist(),
            ctrl=ready.ctrl.tolist(),
            settling_steps=0,
            free_body="sample",
        ),
        robot=dict(
            name="Franka Emika Panda",
            mount_m=[-0.32, 0, 0.86],
            joints=names(m.joint, 9),
            limits=m.jnt_range[:9].tolist(),
            sites=names(m.site, m.nsite),
            cameras=names(m.camera, m.ncam),
            sensors=[],
        ),
        action=dict(
            names=names(m.actuator, m.nu),
            shape=[8],
            mapping="Direct ctrl at each physics step. First 7 joint target radians, last vendor split tendon command from 0 closed to 255 open. Reject invalid inputs in controller.",
            bounds=m.actuator_ctrlrange.tolist(),
            force_limits=m.actuator_forcerange.tolist(),
            neutral=ready.ctrl.tolist(),
            substeps=1,
        ),
        observation=dict(
            dtype="float64",
            provisional="joint positions qpos[:9] and qvel[:9] (7 angles and two finger displacements, SI units), no added noise or filtering. True cube pose qpos[9:16] for diagnostics only. No policy API.",
        ),
        task=dict(
            status="unresolved",
            purpose="Lab collision inspection only. Training objective, reward, horizon and termination not set.",
        ),
        randomization=dict(
            enabled=False,
            seeds=[],
            notes="Fixed ready state. Separate drop and contact probes.",
        ),
        validation=evidence,
    )
    contract.write_text(json.dumps(cfg, indent=2) + "\n")
    (R / "validation.json").write_text(json.dumps(evidence, indent=2) + "\n")
