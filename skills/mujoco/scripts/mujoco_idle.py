"""Measure joint excursions and contact persistence under reset controls."""

import math

import mujoco as mj
import numpy as np


DEFAULTS = dict(peak_m=0.05, peak_deg=25.0, drift_m=0.005, drift_deg=2.0)


def limits(values, allowed):
    if not isinstance(values, dict) or values.keys() - allowed:
        raise ValueError(f"Invalid idle limits: {values}")
    for key, value in values.items():
        if key == "expected_motion":
            if not isinstance(value, str) or not value.strip():
                raise ValueError("Give a reason for expected motion")
        elif type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError(f"Invalid limit for {key}")
    return values


def channels(model, config):
    """Split joint tangent coordinates into linear and angular vectors."""
    defaults = DEFAULTS | limits(config.get("limits", {}), set(DEFAULTS))
    overrides = config.get("joints", {})
    if not isinstance(overrides, dict):
        raise ValueError("Expected joint names mapped to idle limits")
    for name in overrides:
        if not name:
            raise ValueError("Expected a named joint")
        model.joint(name)
    for i, kind in enumerate(model.jnt_type):
        name = model.joint(i).name
        free = kind == mj.mjtJoint.mjJNT_FREE
        linear = free or kind == mj.mjtJoint.mjJNT_SLIDE
        angular = kind != mj.mjtJoint.mjJNT_SLIDE
        keys = {"expected_motion"}
        if linear:
            keys.update(("peak_m", "drift_m"))
        if angular:
            keys.update(("peak_deg", "drift_deg"))
        bounds = defaults | limits(overrides.get(name, {}), keys)
        body = model.body(model.jnt_bodyid[i]).name or f"body#{model.jnt_bodyid[i]}"
        label = f"{body}/{name or f'joint#{i}'}"
        start = int(model.jnt_dofadr[i])
        if linear:
            yield start, label, "m", bounds
        if angular:
            yield start + (3 if free else 0), label, "deg", bounds


def run_idle(model, data, seconds, settle=1.0, config=None):
    """Advance an already initialized scene and return measurements and violations."""
    config = {} if config is None else config
    if not isinstance(config, dict) or config.keys() - {
        "limits",
        "joints",
        "support",
        "max_penetration_m",
    }:
        raise ValueError("Invalid idle configuration")
    if not math.isfinite(seconds) or seconds <= 0 or not math.isfinite(settle) or settle < 0:
        raise ValueError("Use positive idle seconds and nonnegative settling seconds")
    if "max_penetration_m" in config:
        limits({"max_penetration_m": config["max_penetration_m"]}, {"max_penetration_m"})
    required = {}
    support = config.get("support", [])
    if not isinstance(support, list):
        raise ValueError("Expected a list of required support pairs")
    for pair in support:
        if (
            not isinstance(pair, list)
            or len(pair) != 2
            or not all(isinstance(n, str) and n for n in pair)
        ):
            raise ValueError("Support requires pairs of named geoms")
        ids = tuple(sorted(model.geom(n).id for n in pair))
        if ids[0] == ids[1]:
            raise ValueError("Expected distinct support geoms")
        required[ids] = " / ".join(pair)

    dt = model.opt.timestep
    warmup = math.ceil(settle / dt)
    steps = warmup + math.ceil(seconds / dt)
    fields = list(channels(model, config))
    starts = np.array([field[0] for field in fields], dtype=int)
    scale = np.array([1 if unit == "m" else 180 / math.pi for _, _, unit, _ in fields])
    peak, drift, speed = np.zeros((3, len(fields)))
    delta = np.empty(model.nv)
    initial = data.qpos.copy()
    deepest = 0.0
    missing = {}

    def accumulate(target, values):
        squared = np.add.reduceat(values * values, starts)
        np.maximum(target, squared, out=target)

    for step in range(steps + 1):
        if step == steps:
            mj.mj_forward(model, data)
        if data.warning.number.any() or not all(
            np.isfinite(a).all() for a in (data.time, data.qpos, data.qvel, data.qacc, data.act)
        ):
            raise FloatingPointError(f"Invalid idle dynamics at step {step}: {data.warning.number}")
        if step == warmup:
            settled = data.qpos.copy()
        mj.mj_differentiatePos(model, delta, 1, initial, data.qpos)
        accumulate(peak, delta)
        accumulate(speed, data.qvel)
        if step > warmup:
            mj.mj_differentiatePos(model, delta, 1, settled, data.qpos)
            accumulate(drift, delta)
        if step < steps:
            mj.mj_step(model, data)
        # Use contacts from the step's solver evaluation and the final forward pass.
        distances = data.contact.dist
        deepest = max(deepest, -float(distances.min(initial=0)))
        if required and step >= warmup:
            touching = {tuple(sorted(pair)) for pair in data.contact.geom[distances <= 0]}
            for pair, label in required.items():
                if pair not in touching:
                    missing.setdefault(label, step)

    failures = [f"Missing support {pair} at step {step}" for pair, step in missing.items()]
    if deepest > config.get("max_penetration_m", math.inf):
        failures.append(f"Penetration reached {deepest:.6g} m")
    measurements = []
    for i, (_, label, unit, bounds) in enumerate(fields):
        reason = bounds.get("expected_motion")
        values = dict(peak=math.sqrt(peak[i]) * scale[i], drift=math.sqrt(drift[i]) * scale[i])
        for metric, value in values.items():
            limit = bounds[f"{metric}_{unit}"]
            if not reason and value > limit:
                failures.append(f"{label} {metric} {value:.6g} {unit} exceeds {limit:g} {unit}")
        measurements.append(
            dict(
                joint=label,
                unit=unit,
                **values,
                max_speed=math.sqrt(speed[i]) * scale[i],
                expected_motion=reason,
            )
        )
    return dict(
        steps=steps,
        settle_s=warmup * dt,
        idle_s=(steps - warmup) * dt,
        limits=DEFAULTS | config.get("limits", {}),
        max_penetration_m=deepest,
        measurements=measurements,
        failures=failures,
    )
