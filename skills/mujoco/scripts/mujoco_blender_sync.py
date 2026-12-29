#!/usr/bin/env python3
"""Render named MuJoCo cameras in Blender using keyframes or recorded states."""

import argparse
import json
from pathlib import Path
import subprocess
import tempfile

import mujoco as mj
import numpy as np

from mujoco_camera_check import calibration, options
from mujoco_render_views import resolve_keyframe_id, resolve_scene_path
from mujoco_replay import frames
from mujoco_visual import SCRIPTS, blender_executable, material_map, selected_geoms, snapshot


def export_sequence(model, data, sequence, root, cameras, width, height, groups, materials):
    """Export geometry once and stream changed world transforms and materials by geom ID."""
    mask = options(groups).geomgroup
    selected = selected_geoms(model, mask)
    camera_ids = [model.camera(name).id for name in cameras]
    if not cameras or len(set(name.casefold() for name in cameras)) != len(cameras):
        raise ValueError("Select distinct named cameras")
    objects = last_poses = last_colors = None
    with (root / "frames.jsonl").open("w") as stream:
        for index in sequence:
            poses = np.column_stack((data.geom_xpos, data.geom_xmat))
            colors = np.column_stack((model.geom_matid, model.geom_rgba))
            updates, appearances = [], []
            if objects is None:
                objects = snapshot(model, data, root, materials, mask=mask)
                visible = np.zeros(model.ngeom, dtype=bool)
                visible[[item["id"] for item in objects]] = True
            else:
                moved = np.flatnonzero(visible & (poses != last_poses).any(axis=1))
                updates = [[int(i), poses[i].tolist()] for i in moved]
                changed = np.flatnonzero(selected & (colors != last_colors).any(axis=1))
                if changed.size:
                    appearances = snapshot(model, data, root, materials, mask=mask, indices=changed)
                    if {x["id"] for x in appearances} != set(changed[visible[changed]]):
                        raise ValueError("Changing the visible geom set requires a new export")
            last_poses, last_colors = poses, colors
            views = [calibration(model, data, i, width, height) for i in camera_ids]
            record = dict(
                frame=index, time_s=data.time, poses=updates, materials=appearances, cameras=views
            )
            stream.write(json.dumps(record, allow_nan=False) + "\n")
    if objects is None:
        raise ValueError("No input frames")
    return objects


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--key")
    source.add_argument("--replay", type=Path)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--frame", type=int, help="Single zero-based recording index")
    selection.add_argument("--stride", type=int, help="Sample every N recorded frames")
    parser.add_argument("--cameras", nargs="+", required=True)
    parser.add_argument("--groups", type=int, nargs="+", default=[0, 1, 2])
    parser.add_argument("--materials", type=Path)
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=540)
    parser.add_argument("--renderer", choices=("cycles", "eevee"), default="cycles")
    parser.add_argument("--samples", type=int, default=32)
    parser.add_argument(
        "--bevel-mm", type=float, default=0, help="Visual edge radius for boxes and cylinders"
    )
    parser.add_argument("--exposure", type=float, default=0, help="Blender exposure in stops")
    parser.add_argument(
        "--light-span", type=float, help="Lighting rig scale in metres (default: model extent)"
    )
    parser.add_argument("--cpu", action="store_true", help="Force Cycles CPU")
    parser.add_argument("--save-model", action="store_true", help="Pack the first selected pose")
    parser.add_argument(
        "--check-only", action="store_true", help="Check projection and poses without PNGs"
    )
    parser.add_argument("--out-dir", type=Path, required=True)
    args = parser.parse_args()
    if min(args.width, args.height, args.samples) < 1:
        parser.error("Resolution and samples must be positive")
    if (args.stride is not None or args.frame is not None) and not args.replay:
        parser.error("--frame and --stride require --replay")
    if args.cpu and args.renderer != "cycles":
        parser.error("--cpu requires Cycles")
    if args.light_span is not None and not (0 < args.light_span < np.inf):
        parser.error("--light-span must be positive and finite")
    if not np.isfinite([args.bevel_mm, args.exposure]).all() or args.bevel_mm < 0:
        parser.error("Require a finite exposure and nonnegative bevel")
    scene = resolve_scene_path(args.scene)
    model = mj.MjModel.from_xml_path(str(scene))
    data = mj.MjData(model)
    if args.replay:
        sequence = frames(
            model,
            data,
            args.replay,
            scene=scene,
            frame=args.frame,
            stride=1 if args.stride is None else args.stride,
        )
    else:
        key = resolve_keyframe_id(mj, model, args.key)
        if key is not None:
            mj.mj_resetDataKeyframe(model, data, key)
        mj.mj_forward(model, data)
        sequence = [0]
    out = args.out_dir.expanduser().resolve()
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f"Use an empty output directory: {out}")
    blender = blender_executable()
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        objects = export_sequence(
            model,
            data,
            sequence,
            root,
            args.cameras,
            args.width,
            args.height,
            args.groups,
            material_map(args.materials),
        )
        out.mkdir(parents=True, exist_ok=True)
        config = root / "job.json"
        config.write_text(
            json.dumps(
                dict(
                    objects=objects,
                    out=str(out),
                    cpu=args.cpu,
                    save=args.save_model,
                    check_only=args.check_only,
                    renderer=args.renderer,
                    samples=args.samples,
                    center=model.stat.center.tolist(),
                    extent=args.light_span or model.stat.extent,
                    exposure=args.exposure,
                    bevel=args.bevel_mm / 1000,
                    groups=args.groups,
                ),
                allow_nan=False,
            )
        )
        subprocess.run(
            [
                blender,
                "--background",
                "--factory-startup",
                "--disable-autoexec",
                "--python-exit-code",
                "1",
                "--python",
                str(SCRIPTS / "blender_sync.py"),
                "--",
                str(config),
            ],
            check=True,
        )
    print(out / "sync.jsonl")


if __name__ == "__main__":
    main()
