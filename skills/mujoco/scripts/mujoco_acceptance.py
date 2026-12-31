#!/usr/bin/env python3
"""Run named, repeatable contact and motion probes on a compiled MuJoCo scene."""

import argparse
from contextlib import contextmanager
import copy
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from path_utils import resolve_scene_model_path


def fields(obj, allowed):
    if not isinstance(obj, dict) or set(obj) - set(allowed):
        raise ValueError(f"Expected an object with fields {sorted(allowed)}, got {obj!r}")
    return obj


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"Expected a finite number, got {value!r}")
    return float(value)


def named_map(stage, field):
    pairs = stage.get(field, {})
    if not isinstance(pairs, dict) or not all(isinstance(k, str) and k.strip() for k in pairs):
        raise ValueError(f"{field} requires a map of names to values")
    return pairs.items()


def configure(m, d, stage):
    fields(
        stage,
        (
            "name",
            "steps",
            "ctrl",
            "surfacevel",
            "joint",
            "dx",
            "dy",
            "dz",
            "speed",
            "touch",
            "avoid",
            "contact",
            "inside",
            "hold",
        ),
    )
    if type(stage["steps"]) is not int or stage["steps"] < 1:
        raise ValueError("Stage steps must be a positive integer")
    for name, target in named_map(stage, "ctrl"):
        i, value = m.actuator(name).id, number(target)
        lo, hi = m.actuator_ctrlrange[i]
        if m.actuator_ctrllimited[i] and not lo <= value <= hi:
            raise ValueError(f"Control {name}={value} outside [{lo}, {hi}]")
        d.ctrl[i] = value
    for name, vector in named_map(stage, "surfacevel"):
        if not isinstance(vector, list) or len(vector) not in (3, 6):
            raise ValueError(f"Expected 3 or 6 surface velocity components for {name}")
        m.geom_surfacevel[m.geom(name).id] = [number(v) for v in vector] + [0.0] * (6 - len(vector))
        m.flg_surfacevel = 1


def contact_probes(m, stage):
    probes = []
    for kind in ("touch", "avoid", "contact"):
        pairs = stage.get(kind, [])
        if not isinstance(pairs, list):
            raise ValueError(f"{kind} requires a list of geom pairs")
        for pair in pairs:
            if (
                not isinstance(pair, list)
                or len(pair) != 2
                or pair[0] == pair[1]
                or not all(isinstance(name, str) and name.strip() for name in pair)
            ):
                raise ValueError(f"Expected two distinct geom names, got {pair!r}")
            a, b = (m.geom(name).id for name in pair)
            probes.append((kind, pair, min(a, b), max(a, b)))
    return probes


def active_pairs(d):
    # Exclude inactive gaps, margin-only proximity and contacts outside the solver.
    mask = (d.contact.efc_address >= 0) & (d.contact.dist <= 0)
    return {(min(a, b), max(a, b)) for a, b in d.contact.geom[mask] if a >= 0 and b >= 0}


class HoldProbe:
    """Measure body-origin motion and contact continuity over a settled stage."""

    def __init__(self, m, name, spec):
        fields(spec, ("max_span_m", "max_rms_speed_m_s", "contact_fraction"))
        self.name = name
        self.body = m.body(name).id
        self.span_limit = number(spec["max_span_m"])
        self.speed_limit = number(spec["max_rms_speed_m_s"])
        if min(self.span_limit, self.speed_limit) < 0:
            raise ValueError("Hold tolerances must be nonnegative")
        self.targets = {}
        for geom, fraction in named_map(spec, "contact_fraction"):
            target = m.geom(geom).id
            if m.geom_bodyid[target] == self.body or not 0 <= number(fraction) <= 1:
                raise ValueError("Hold contacts need an external geom and a fraction in [0, 1]")
            self.targets[target] = (geom, fraction)
        self.hits = dict.fromkeys(self.targets, 0)
        self.lo = np.full(3, np.inf)
        self.hi = -self.lo
        self.squares = np.zeros(3)
        self.count = 0

    def sample(self, m, d, pairs):
        pos = d.xpos[self.body]
        self.lo = np.minimum(self.lo, pos)
        self.hi = np.maximum(self.hi, pos)
        velocity = np.empty(6)
        mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_XBODY, self.body, velocity, 0)
        self.squares += velocity[3:] ** 2
        self.count += 1
        # A compound workpiece can have several contact points on the same surface.
        touching = set()
        for a, b in pairs:
            if m.geom_bodyid[a] == self.body:
                touching.add(b)
            if m.geom_bodyid[b] == self.body:
                touching.add(a)
        for target in self.targets.keys() & touching:
            self.hits[target] += 1

    def result(self):
        span = self.hi - self.lo
        rms = np.sqrt(self.squares / self.count)
        speed = float(np.linalg.norm(rms))
        contacts = {}
        ok = bool(span.max() <= self.span_limit and speed <= self.speed_limit)
        for target, (geom, limit) in self.targets.items():
            fraction = self.hits[target] / self.count
            contacts[geom] = dict(fraction=fraction, minimum=limit)
            ok = ok and fraction >= limit
        return dict(
            metric="hold", name=self.name, samples=self.count, span_xyz_m=span.tolist(),
            max_span_m=self.span_limit, rms_xyz_m_s=rms.tolist(), rms_speed_m_s=speed,
            max_rms_speed_m_s=self.speed_limit, contacts=contacts, ok=ok,
        )


def clearance(m, d, geom, region):
    """Minimum signed clearance of all eight box corners in an oriented box site."""
    g, s = m.geom(geom).id, m.site(region).id
    box = int(mj.mjtGeom.mjGEOM_BOX)
    if m.geom_type[g] != box or m.site_type[s] != box:
        raise ValueError("Inside requires a box geom and a box site")
    world_to_site = d.site_xmat[s].reshape(3, 3).T
    center = world_to_site @ (d.geom_xpos[g] - d.site_xpos[s])
    extents = np.abs(world_to_site @ d.geom_xmat[g].reshape(3, 3)) @ m.geom_size[g]
    return float(np.min(m.site_size[s] - np.abs(center) - extents))


def endpoint_checks(m, d, stage, start):
    for metric in ("joint", "dx", "dy", "dz", "speed"):
        for name, limits in named_map(stage, metric):
            if not isinstance(limits, list) or len(limits) != 2:
                raise ValueError(f"Expected [min, max] for {metric} {name}")
            lo, hi = map(number, limits)
            if lo > hi:
                raise ValueError(f"Reversed bounds for {metric} {name}")
            if metric == "joint":
                q = d.joint(name).qpos
                if q.size != 1:
                    raise ValueError(f"Expected a slide or hinge joint for {name}")
                value = float(q[0])
            elif metric == "speed":
                vel = np.empty(6)
                mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_XBODY, m.body(name).id, vel, 0)
                value = float(np.linalg.norm(vel[3:]))
            else:
                i = m.body(name).id
                value = float((d.xpos[i] - start[i])["xyz".index(metric[1])])
            yield dict(metric=metric, name=name, value=value, bounds=limits, ok=lo <= value <= hi)
    for name, site in named_map(stage, "inside"):
        if not isinstance(site, str) or not site.strip():
            raise ValueError(f"Expected a box site name for {name}")
        margin = clearance(m, d, name, site)
        yield dict(metric="inside", name=name, site=site, clearance_m=margin, ok=margin >= -1e-12)


@contextmanager
def rk4_contacts(m, d, observe, steps):
    """Observe the four force evaluations before MuJoCo discards intermediate contacts."""
    if m.opt.integrator != mj.mjtIntegrator.mjINT_RK4:
        yield
        return
    # This callback is process-wide. Never displace an application's controller.
    if mj.get_mjcb_control() is not None:
        raise ValueError("Run RK4 acceptance in a separate process without a control callback")
    count = 0

    def inspect_contacts(model, data):
        nonlocal count
        if data is d:
            observe()
            count += 1

    mj.set_mjcb_control(inspect_contacts)
    try:
        yield
    finally:
        mj.set_mjcb_control(None)
    if count != 4 * steps:
        raise ValueError("Could not observe all RK4 contact evaluations. Check actuation flags.")


def run_stage(m, d, stage, limit):
    configure(m, d, stage)
    probes = contact_probes(m, stage)
    holds = [HoldProbe(m, name, spec) for name, spec in named_map(stage, "hold")]
    scratch = mj.MjData(m) if holds else None

    def monitor(data):
        if holds:
            pairs = active_pairs(data)
            for hold in holds:
                hold.sample(m, data, pairs)

    seen = set()
    depth = 0.0

    def observe():
        nonlocal depth
        if d.ncon:
            depth = max(depth, -float(d.contact.dist.min()))
        if probes:
            pairs = active_pairs(d)
            seen.update(pairs)
            return pairs

    def sample(step):
        if np.any(d.warning.number):
            warnings = [mj.mjtWarning(int(i)).name for i in np.flatnonzero(d.warning.number)]
            raise ValueError(f"{stage['name']} step {step}: {warnings}")
        if not all(np.isfinite(v).all() for v in (d.qpos, d.qvel, d.qacc, d.act, d.ctrl, d.time)):
            raise ValueError(f"{stage['name']} step {step}: non-finite state")
        return observe()

    mj.mj_forward(m, d)
    start, start_time = d.xpos.copy(), d.time
    sample(0)
    monitor(d)
    with rk4_contacts(m, d, observe, stage["steps"]):
        for step in range(1, stage["steps"] + 1):
            mj.mj_step(m, d)
            sample(step)
            if holds and step < stage["steps"]:
                # mj_step can leave derived poses at a solver substep. Keep extra
                # forward passes and their warm starts out of the actual rollout.
                mj.mj_copyData(scratch, m, d)
                mj.mj_forward(m, scratch)
                monitor(scratch)
    # The last solver contact can disappear at the integrated endpoint.
    mj.mj_forward(m, d)
    final = sample(stage["steps"])
    monitor(d)
    checks = list(endpoint_checks(m, d, stage, start))
    checks.extend(hold.result() for hold in holds)
    for kind, pair, a, b in probes:
        present = (a, b) in (final if kind == "contact" else seen)
        checks.append(
            dict(metric=kind, geoms=pair, present=present, ok=present != (kind == "avoid"))
        )
    if limit is not None:
        checks.append(dict(metric="penetration", max_m=limit, value=depth, ok=depth <= limit))
    return dict(
        name=stage["name"],
        steps=stage["steps"],
        start_s=start_time,
        end_s=d.time,
        max_penetration_m=depth,
        checks=checks,
        ok=all(c["ok"] for c in checks),
    )


def validate(model, plan, key=None):
    """Repeat the full plan at equal physical durations for each requested timestep."""
    fields(plan, ("stages", "max_penetration_m", "repeat_atol", "timestep_divisors"))
    divisors = plan.get("timestep_divisors", [])
    if not isinstance(divisors, list) or any(type(v) is not int or v < 2 for v in divisors):
        raise ValueError("timestep_divisors must be a list of integers greater than one")
    if len(set(divisors)) != len(divisors):
        raise ValueError("Duplicate timestep divisor")
    report = run_trials(model, plan, key)
    if divisors:
        report["nominal_ok"] = report["ok"]
        report["refinements"] = []
        for divisor in divisors:
            refined = copy.copy(model)
            refined.opt.timestep /= divisor
            stages = [dict(s, steps=s["steps"] * divisor) for s in plan["stages"]]
            result = run_trials(refined, dict(plan, stages=stages), key)
            report["refinements"].append(result)
            report["ok"] = report["ok"] and result["ok"]
    return report


def run_trials(model, plan, key):
    """Run the same sequence twice. Neither controls nor surface edits escape a trial."""
    stages = plan["stages"]
    if not isinstance(stages, list) or not stages:
        raise ValueError("Provide at least one stage")
    names = [s["name"] for s in stages]
    if not all(isinstance(n, str) and n.strip() for n in names) or len(set(names)) != len(names):
        raise ValueError("Use unique nonempty stage names")
    tol = number(plan.get("repeat_atol", 1e-9))
    limit = number(plan["max_penetration_m"]) if "max_penetration_m" in plan else None
    if tol < 0 or (limit is not None and limit < 0):
        raise ValueError("Tolerances must be nonnegative")
    trials, baseline = [], []
    error = 0.0
    for trial in range(2):
        m = copy.copy(model)
        d = mj.MjData(m)
        if key is not None:
            mj.mj_resetDataKeyframe(m, d, m.key(key).id)
        results = []
        for i, stage in enumerate(stages):
            results.append(run_stage(m, d, stage, limit))
            state = np.concatenate((d.qpos, d.qvel, d.act, d.ctrl, [d.time]))
            if trial == 0:
                baseline.append(state)
            else:
                error = max(error, float(np.max(np.abs(state - baseline[i]))))
        trials.append(results)
    return dict(
        ok=error <= tol and all(r["ok"] for run in trials for r in run),
        mujoco=mj.__version__,
        key=key,
        timestep_s=model.opt.timestep,
        repeat_atol=tol,
        max_endpoint_delta=error,
        trials=trials,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model")
    parser.add_argument("--key")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--plan", type=Path, help="JSON stage plan")
    mode.add_argument("--steps", type=int, default=500, help="Passive steps when no plan is given")
    parser.add_argument("--out", type=Path, help="Save the JSON report to a new file")
    args = parser.parse_args()
    try:
        path = resolve_scene_model_path(args.model)
        plan = (
            json.loads(args.plan.read_text())
            if args.plan
            else {"stages": [{"name": "baseline", "steps": args.steps}]}
        )
        report = validate(mj.MjModel.from_xml_path(str(path)), plan, args.key)
    except (KeyError, OSError, OverflowError, TypeError, ValueError, mj.FatalError) as exc:
        report = {"ok": False, "error": str(exc)}
    text = json.dumps(report, indent=2, allow_nan=False)
    print(text)
    if args.out:
        try:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            with args.out.open("x", encoding="utf-8") as dest:
                dest.write(text + "\n")
        except OSError as exc:
            parser.error(str(exc))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
