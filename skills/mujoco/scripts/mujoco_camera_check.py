#!/usr/bin/env python3
"""Capture calibrated MuJoCo camera observations and check depth and IDs against scene rays."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from urllib.parse import quote

import mujoco as mj
import numpy as np

from mujoco_render_views import resolve_keyframe_id, resolve_scene_path, write_png


def calibration(model, data, index, width, height):
    """Return camera-to-world frames and the rendered pixel intrinsics after mj_forward."""
    if not 0 <= index < model.ncam or min(width, height) <= 0:
        raise ValueError("Invalid camera index or resolution")
    view = mj.MjvCamera()
    view.type = mj.mjtCamera.mjCAMERA_FIXED
    view.fixedcamid = index
    scene = mj.MjvScene()
    mj.mjv_updateCamera(model, data, view, scene)
    cam = mj.mjv_averageCamera(*scene.camera)
    # MuJoCo 4 stores half-width for physical sensors and zero for aspect-based views.
    span_y = cam.frustum_top - cam.frustum_bottom
    span_x = 2 * cam.frustum_width or span_y * width / height
    near, far = cam.frustum_near, cam.frustum_far
    if not (0 < near < far and span_x > 0 and span_y > 0):
        raise ValueError(f"Invalid camera frustum for camera {index}")
    scale = 1.0 if cam.orthographic else near
    fx, fy = scale * width / span_x, scale * height / span_y
    cx = width * (0.5 - cam.frustum_center / span_x)
    cy = height * cam.frustum_top / span_y
    rotation = data.cam_xmat[index].reshape(3, 3)
    return dict(
        name=model.camera(index).name,
        time_s=float(data.time),
        resolution=[width, height],
        projection="orthographic" if cam.orthographic else "perspective",
        fovy=float(model.cam_fovy[index]),
        clip_m=[near, far],
        position_m=data.cam_xpos[index].tolist(),
        rotation_blender=rotation.tolist(),
        rotation_RDF_to_world=(rotation @ np.diag([1, -1, -1])).tolist(),
        K=[[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
    )


def options(groups):
    """Hide sites and diagnostics and share the visibility mask with ray tracing."""
    opt = mj.MjvOption()
    opt.geomgroup[:] = 0
    for group in groups:
        if not 0 <= group < len(opt.geomgroup):
            raise ValueError(f"Unknown geom group {group}")
        opt.geomgroup[group] = 1
    opt.sitegroup[:] = 0
    opt.flags[mj.mjtVisFlag.mjVIS_RANGEFINDER] = 0
    opt.flags[mj.mjtVisFlag.mjVIS_TENDON] = 0
    return opt


def make_renderer(model, width, height):
    """Allocate the requested framebuffer without changing the model's defaults."""
    settings = model.vis.global_
    original = settings.offwidth, settings.offheight
    try:
        settings.offwidth, settings.offheight = width, height
        return mj.Renderer(model, height, width, max_geom=model.ngeom + 1000)
    finally:
        settings.offwidth, settings.offheight = original


def instance_ids(model, raw):
    """Map native (object ID, object type) pixels to geom and body IDs."""
    valid = raw[..., 1] == int(mj.mjtObj.mjOBJ_GEOM)
    ids = np.where(valid, raw[..., 0], -1)
    if np.any((ids[valid] < 0) | (ids[valid] >= model.ngeom)):
        raise ValueError("Invalid geom ID in segmentation buffer")
    bodies = np.full_like(ids, -1)
    bodies[valid] = model.geom_bodyid[ids[valid]]
    return ids, bodies


def check_rays(model, data, camera, ids, depth, mask):
    """Compare interior pixel centers with ray hits, using optical-axis depth in meters."""
    width, height = camera["resolution"]
    if ids.shape != (height, width) or depth.shape != ids.shape:
        raise ValueError("Depth and segmentation shapes must match camera resolution")
    # Skip silhouette pixels where rasterization and analytical surfaces often differ.
    center = ids[1:-1, 1:-1]
    inside = center >= 0
    for y in range(3):
        for x in range(3):
            inside &= center == ids[y : y + center.shape[0], x : x + center.shape[1]]
    pixels = np.flatnonzero(inside)
    samples = pixels[np.linspace(0, len(pixels) - 1, min(len(pixels), 400), dtype=int)]
    k = np.asarray(camera["K"])
    rotation = np.asarray(camera["rotation_RDF_to_world"])
    eye = np.asarray(camera["position_m"])
    near, far = camera["clip_m"]
    geom = np.empty(1, dtype=np.int32)
    errors = []
    passed = 0
    for pixel in samples:
        y, x = np.unravel_index(pixel, center.shape)
        y, x = y + 1, x + 1
        u, v = (x + 0.5 - k[0, 2]) / k[0, 0], (y + 0.5 - k[1, 2]) / k[1, 1]
        if camera["projection"] == "orthographic":
            start = eye + rotation @ [u, v, near]
            direction = rotation[:, 2]
        else:
            direction = rotation @ [u, v, 1.0]
            start = eye + near * direction
        norm = np.linalg.norm(direction)
        distance = mj.mj_ray(model, data, start, direction / norm, mask, True, -1, geom)
        if distance < 0 or geom[0] != ids[y, x]:
            continue
        z = near + distance / norm
        error = abs(z - float(depth[y, x]))
        errors.append(float(error))
        if z <= far and error <= 0.001 + 0.002 * z:
            passed += 1
    matched = len(errors)
    return dict(
        ok=matched >= 15 and matched >= 0.9 * len(samples) and passed >= 0.95 * matched,
        sampled=len(samples),
        geom_id_matches=matched,
        depth_matches=passed,
        median_error_m=float(np.median(errors)) if errors else None,
        max_error_m=max(errors, default=None),
    )


def capture(model, data, cameras, width, height, groups, out_dir):
    """Capture one state without stepping physics. Return per-camera diagnostics."""
    names = cameras or [model.camera(i).name for i in range(model.ncam) if model.camera(i).name]
    if not names or not all(names) or len({name.casefold() for name in names}) != len(names):
        raise ValueError("Select one or more distinct named cameras")
    views = {name: calibration(model, data, model.camera(name).id, width, height) for name in names}
    opt = options(groups)
    out_dir = Path(out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        raise FileExistsError(f"Use an empty output directory: {out_dir}")
    truth = out_dir / "truth"
    truth.mkdir(exist_ok=True, parents=True)
    results = {}
    with make_renderer(model, width, height) as renderer:
        for name, camera in views.items():
            stem = quote(name, safe="")
            camera.update(file_stem=stem, geom_groups=list(groups))
            renderer.update_scene(data, camera=name, scene_option=opt)
            rgb = renderer.render()
            renderer.enable_depth_rendering()
            depth = renderer.render()
            renderer.disable_depth_rendering()
            renderer.enable_segmentation_rendering()
            ids, bodies = instance_ids(model, renderer.render())
            renderer.disable_segmentation_rendering()
            write_png(out_dir / f"{stem}.png", rgb)
            np.savez_compressed(truth / f"{stem}.npz", depth_m=depth, geom=ids, body=bodies)
            near, far = camera["clip_m"]
            depth_ok = bool(
                np.isfinite(depth).all()
                and depth.min() >= near * 0.999
                and depth.max() <= far * 1.001
            )
            rgb_ok = bool(rgb.shape == (height, width, 3) and np.any(rgb != rgb[0, 0]))
            rays = check_rays(model, data, camera, ids, depth, opt.geomgroup) if depth_ok else None
            results[name] = dict(
                ok=rgb_ok and depth_ok and rays["ok"], rgb=rgb_ok, depth=depth_ok, rays=rays
            )
    instances = dict(
        geom=[model.geom(i).name for i in range(model.ngeom)],
        body=[model.body(i).name for i in range(model.nbody)],
    )
    for path, content in (
        (truth / "instances.json", instances),
        (out_dir / "calibration.json", views),
        (truth / "checks.json", results),
    ):
        path.write_text(json.dumps(content, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", help="MJCF scene file")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--key", help="Keyframe name, ID or first")
    source.add_argument("--replay", type=Path, help="Recording from mujoco_record.py")
    parser.add_argument("--frame", type=int, help="Zero-based replay frame (default 0)")
    parser.add_argument("--cameras", nargs="+", help="Default: all named cameras")
    parser.add_argument(
        "--groups", nargs="+", type=int, default=[0, 1, 2], help="Visible geom groups"
    )
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=540)
    parser.add_argument("--out-dir", type=Path, required=True)
    args = parser.parse_args()
    if args.frame is not None and (args.replay is None or args.frame < 0):
        parser.error("--frame requires --replay and a nonnegative index")
    try:
        scene = resolve_scene_path(args.scene)
        model = mj.MjModel.from_xml_path(str(scene))
        data = mj.MjData(model)
        if args.replay:
            from mujoco_replay import restore_frame

            restore_frame(model, data, args.replay, args.frame or 0, scene=scene)
        else:
            key = resolve_keyframe_id(mj, model, args.key)
            if key is not None:
                mj.mj_resetDataKeyframe(model, data, key)
            mj.mj_forward(model, data)
        results = capture(
            model,
            data,
            args.cameras,
            args.width,
            args.height,
            args.groups,
            args.out_dir.expanduser(),
        )
    except (ValueError, KeyError, IndexError, OSError) as exc:
        parser.error(str(exc))
    for name, result in results.items():
        print(name, "PASS" if result["ok"] else "FAIL", result)
    return 0 if all(item["ok"] for item in results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
