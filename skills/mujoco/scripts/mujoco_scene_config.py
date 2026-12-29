#!/usr/bin/env python3
"""Resolve one reproducible scene description for MJCF and Blender builders."""

import argparse
import json
import math
from pathlib import Path
import random


# MuJoCo shadow map size, offscreen MSAA and Blender Cycles samples.
_QUALITY = {
    "low": (512, 0, 8),
    "balanced": (2048, 2, 32),
    "high": (4096, 4, 128),
}


def _overlay(base, patch, path="scene"):
    if not isinstance(patch, dict):
        raise ValueError(f"Expected a preset object at {path}")
    result = dict(base)
    for key, value in patch.items():
        if key not in base:
            raise ValueError(f"Unknown preset field: {path}.{key}")
        if isinstance(base[key], dict) and "uniform" not in base[key]:
            result[key] = _overlay(base[key], value, f"{path}.{key}")
        else:
            result[key] = value
    return result


def _sample(value, rng, path="scene"):
    if isinstance(value, list):
        return [_sample(v, rng, f"{path}[{i}]") for i, v in enumerate(value)]
    if isinstance(value, dict):
        if "uniform" not in value:
            return {k: _sample(value[k], rng, f"{path}.{k}") for k in sorted(value)}
        bounds = value["uniform"]
        if (
            len(value) != 1
            or not isinstance(bounds, list)
            or len(bounds) != 2
            or not all(type(v) in (float, int) and math.isfinite(v) for v in bounds)
            or bounds[0] > bounds[1]
            or not math.isfinite(bounds[1] - bounds[0])
        ):
            raise ValueError(f"Expected finite ordered uniform bounds at {path}")
        return rng.uniform(*bounds)
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError(f"Expected a finite number at {path}")
    return value


def resolve_scene(recipe, *, preset="default", seed=0, quality="balanced"):
    """Apply a named scene override and sample bounds once, independently of quality."""
    if not isinstance(recipe, dict) or recipe.keys() - {"scene", "presets"}:
        raise ValueError("Expected a recipe with scene and optional presets")
    scene = recipe.get("scene")
    presets = recipe.get("presets", {})
    if (
        not isinstance(scene, dict)
        or not scene
        or "uniform" in scene
        or not isinstance(presets, dict)
    ):
        raise ValueError("Expected a nonempty scene and an optional presets object")
    if preset != "default" and preset not in presets:
        raise ValueError(f"Unknown preset: {preset}")
    if quality not in _QUALITY:
        raise ValueError(f"Unknown render quality: {quality}")
    if type(seed) is not int or seed < 0:
        raise ValueError("Expected a nonnegative integer seed")
    merged = _overlay(scene, presets.get(preset, {}))
    shadowsize, offsamples, samples = _QUALITY[quality]
    return {
        "preset": preset,
        "seed": seed,
        "scene": _sample(merged, random.Random(seed)),
        "render": {
            "quality": quality,
            "mjcf": {"shadowsize": shadowsize, "offsamples": offsamples},
            "cycles_samples": samples,
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recipe", type=Path)
    parser.add_argument("--preset", default="default")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--quality", choices=_QUALITY, default="balanced")
    parser.add_argument("--out", type=Path, help="Create a new JSON file instead of printing")
    args = parser.parse_args()
    try:
        recipe = json.loads(args.recipe.expanduser().read_bytes())
        resolved = resolve_scene(recipe, preset=args.preset, seed=args.seed, quality=args.quality)
        text = json.dumps(resolved, indent=2, allow_nan=False)
        if args.out:
            with args.out.expanduser().open("x", encoding="utf-8") as stream:
                stream.write(text + "\n")
        else:
            print(text)
    except (OSError, ValueError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
