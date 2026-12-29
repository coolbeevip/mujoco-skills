"""Snapshot compiled MuJoCo visuals, leaving physics state and stepping to MuJoCo."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import warnings

import mujoco
import numpy as np

SCRIPTS = Path(__file__).resolve().parent


def mesh_arrays(model, i):
    def span(kind):
        start = getattr(model, f"mesh_{kind}adr")[i]
        return slice(start, start + getattr(model, f"mesh_{kind}num")[i])

    faces = span("face")
    arrays = dict(vertices=model.mesh_vert[span("vert")], faces=model.mesh_face[faces])
    if model.mesh_normalnum[i]:
        arrays["normals"] = model.mesh_normal[span("normal")][
            model.mesh_facenormal[faces]
        ]
    if model.mesh_texcoordnum[i]:
        arrays["uv"] = model.mesh_texcoord[span("texcoord")][
            model.mesh_facetexcoord[faces]
        ].copy()
        arrays["uv"][..., 1] = 1 - arrays["uv"][..., 1]
    return arrays


def material_map(path):
    if not path:
        return {}
    path = path.expanduser().resolve()
    result = {}
    for selector, value in json.loads(path.read_text()).items():
        directory = (path.parent / value).resolve()
        maps = {}
        for role in ("color", "roughness", "metallic", "normal"):
            for ext in ("jpg", "png"):
                image = directory / f"{role}.{ext}"
                if image.is_file():
                    maps[role] = str(image)
                    break
        if "color" not in maps:
            raise ValueError(f"No color.jpg or color.png in {directory}")
        result[selector] = maps
    return result


def selected_geoms(model, mask):
    """Match the visualizer's treatment of group IDs outside the mask range."""
    return mask[np.clip(model.geom_group, 0, len(mask) - 1)].astype(bool)


def compiled_maps(model, mat, root, name):
    from mujoco_render_views import write_png

    roles = mujoco.mjtTextureRole
    maps = {}
    for role, channel in (
        ("color", roles.mjTEXROLE_RGB),
        ("roughness", roles.mjTEXROLE_ROUGHNESS),
        ("metallic", roles.mjTEXROLE_METALLIC),
        ("normal", roles.mjTEXROLE_NORMAL),
    ):
        tex = model.mat_texid[mat, channel]
        if tex < 0:
            continue
        if model.tex_type[tex] != mujoco.mjtTexture.mjTEXTURE_2D:
            warnings.warn(f"Skipping non-2D {role} texture on {name}")
            continue
        path = root / f"texture_{tex}_{role}.png"
        if not path.exists():
            shape = model.tex_height[tex], model.tex_width[tex], model.tex_nchannel[tex]
            start = model.tex_adr[tex]
            pixels = model.tex_data[start : start + np.prod(shape)].reshape(shape)
            if shape[-1] == 1:
                pixels = np.repeat(pixels, 3, axis=2)
            write_png(path, pixels)
        maps[role] = str(path)
    return maps


def snapshot(model, data, root, materials, *, mask=None, indices=None):
    groups = mujoco.MjvOption().geomgroup if mask is None else mask
    selected = selected_geoms(model, groups)
    used = set()
    objects = []
    for i in range(model.ngeom) if indices is None else indices:
        mat = model.geom_matid[i]
        rgba = model.geom_rgba[i]
        if mat >= 0 and np.array_equal(rgba, [0.5, 0.5, 0.5, 1]):
            rgba = model.mat_rgba[mat]
        if not selected[i] or rgba[3] <= 0:
            continue
        kind = mujoco.mjtGeom(model.geom_type[i]).name.removeprefix("mjGEOM_").lower()
        name = model.geom(i).name or f"geom_{i}"
        size = model.geom_size[i].tolist()
        if kind == "plane":
            size[:2] = [s or 3 * float(model.stat.extent) for s in size[:2]]
        mesh = None
        if kind == "mesh":
            index = model.geom_dataid[i]
            mesh = f"mesh_{index}.npz"
            if not (root / mesh).exists():
                np.savez(root / mesh, **mesh_arrays(model, index))
        elif kind not in {"sphere", "box", "plane", "capsule", "cylinder", "ellipsoid"}:
            raise ValueError(f"Unsupported visual geom {name}: {kind}")

        material = model.material(mat).name if mat >= 0 else ""
        maps = {}
        repeat = None
        uniform = False
        for selector in (f"geom:{name}", f"material:{material}"):
            if selector in materials:
                maps = materials[selector]
                used.add(selector)
                break
        if mat >= 0 and not maps:
            maps = compiled_maps(model, mat, root, name)
            if maps:
                repeat = model.mat_texrepeat[mat].tolist()
                uniform = bool(model.mat_texuniform[mat])
        rough = float(model.mat_roughness[mat]) if mat >= 0 else -1
        metal = float(model.mat_metallic[mat]) if mat >= 0 else -1
        objects.append(
            dict(
                id=int(i),
                visual_only=not (model.geom_contype[i] or model.geom_conaffinity[i]),
                name=name,
                body=model.body(model.geom_bodyid[i]).name,
                kind=kind,
                size=size,
                mesh=mesh,
                pos=data.geom_xpos[i].tolist(),
                rotation=data.geom_xmat[i].reshape(3, 3).tolist(),
                rgba=rgba.tolist(),
                material=material,
                maps=maps,
                repeat=repeat,
                uniform=uniform,
                roughness=rough if rough >= 0 else 0.48,
                metallic=max(metal, 0),
                emission=float(model.mat_emission[mat]) if mat >= 0 else 0,
            )
        )
    if indices is None:
        if not objects:
            raise ValueError("No visible geometry in selected groups.")
        if unused := materials.keys() - used:
            raise ValueError(f"Unmatched PBR selectors: {sorted(unused)}")
    return objects


def camera_views(model, data, cameras):
    scene = mujoco.MjvScene(model, maxgeom=1)
    result = {}
    for name, camera in cameras.items():
        mujoco.mjv_updateCamera(model, data, camera, scene)
        c = mujoco.mjv_averageCamera(*scene.camera)
        result[name] = dict(
            eye=c.pos.tolist(),
            target=(c.pos + c.forward).tolist(),
            up=c.up.tolist(),
            near=c.frustum_near,
            far=c.frustum_far,
            ortho=bool(c.orthographic),
            top=c.frustum_top,
            bottom=c.frustum_bottom,
        )
    return result


def blender_executable():
    blender = os.getenv("BLENDER_BIN") or shutil.which("blender")
    if (
        not blender
        and Path("/Applications/Blender.app/Contents/MacOS/Blender").exists()
    ):
        blender = "/Applications/Blender.app/Contents/MacOS/Blender"
    if not blender:
        raise RuntimeError("Install Blender or set BLENDER_BIN to its executable.")
    return blender


def export_views(model, data, cameras, out, stem, args):
    blender = blender_executable()
    keep = args.save_model or args.backend == "blender"
    outputs = [out / f"{stem}.{ext}" for ext in ("blend", "glb")] if keep else []
    for path in outputs:
        if path.exists():
            raise FileExistsError(
                f"Preserving existing model: {path}. Choose a fresh --out-dir."
            )
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        job = dict(
            objects=snapshot(model, data, root, material_map(args.materials)),
            views=camera_views(model, data, cameras),
            width=args.width,
            height=args.height,
            save=keep,
        )
        config = root / "job.json"
        config.write_text(json.dumps(job, allow_nan=False))
        subprocess.run(
            [
                blender,
                "--background",
                "--factory-startup",
                "--disable-autoexec",
                "--python-exit-code",
                "1",
                "--python",
                str(SCRIPTS / "blender_snapshot.py"),
                "--",
                str(config),
            ],
            check=True,
        )
        if args.backend == "filament":
            subprocess.run(
                ["node", str(SCRIPTS / "filament" / "render.cjs"), str(config)],
                check=True,
            )
            for view in cameras:
                outputs.append(out / f"{stem}_{view}.png")
                shutil.copyfile(root / f"{view}.png", outputs[-1])
        if keep:
            for path in outputs[:2]:
                shutil.copyfile(root / ("scene" + path.suffix), path)
    return outputs
