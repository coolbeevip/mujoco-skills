"""Export explicitly marked static Blender meshes and primitive collision proxies."""

import argparse
import math
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET


def numbers(values):
    return " ".join(f"{x:.9g}" for x in values)


def write_obj(path, mesh, scale):
    from mathutils import Vector

    mesh.calc_loop_triangles()
    uv = mesh.uv_layers.active
    with path.open("x") as out:
        for v in mesh.vertices:
            print("v", numbers(v.co * scale), file=out)
        if uv:
            for loop in uv.data:
                print("vt", numbers(loop.uv), file=out)
        inverse = Vector(1 / s for s in scale)
        for n in mesh.corner_normals:
            print("vn", numbers((n.vector * inverse).normalized()), file=out)
        for tri in mesh.loop_triangles:
            print(
                "f",
                *(
                    f"{v + 1}/{i + 1 if uv else ''}/{i + 1}"
                    for v, i in zip(tri.vertices, tri.loops)
                ),
                file=out,
            )


def proxy_size(kind, half, name):
    """Interpret evaluated local bounds as outer dimensions, with local Z axial."""
    x, y, z = half
    if kind == "box":
        return half
    if not math.isclose(x, y, rel_tol=1e-5):
        raise ValueError(f"Use equal local X/Y diameters for {name}")
    if kind == "sphere":
        if not math.isclose(x, z, rel_tol=1e-5):
            raise ValueError(f"Use equal diameters for {name}")
        return (x,)
    if kind == "capsule":
        if z <= x:
            raise ValueError(f"Capsule {name} needs total height above its diameter")
        return x, z - x
    return x, z


def export(directory):
    import bpy
    from mathutils import Vector

    scene = bpy.context.scene
    if scene.unit_settings.scale_length != 1:
        raise ValueError("Use metre units (Unit Scale 1).")
    objects = [o for o in bpy.context.view_layer.objects if "mj_role" in o]
    roles = ("solid", "visual", "box", "sphere", "capsule", "cylinder")
    if not objects:
        raise ValueError(f"Mark static mesh objects with mj_role in {roles}")
    xml = ET.Element("mujoco", model="environment")
    assets = ET.SubElement(xml, "asset")
    world = ET.SubElement(xml, "worldbody")
    deps = bpy.context.evaluated_depsgraph_get()
    for i, source in enumerate(objects):
        role = source["mj_role"]
        if source.type != "MESH" or role not in roles:
            raise ValueError(f"Invalid static mesh or mj_role on {source.name}")
        obj = source.evaluated_get(deps)
        pos, rot, scale = obj.matrix_world.decompose()
        if min(scale) <= 0 or not obj.matrix_world.to_3x3().is_orthogonal_axis_vectors:
            raise ValueError(f"Apply shear/reflections before exporting {source.name}")
        mesh = obj.data
        bounds = [Vector(p) * scale for p in obj.bound_box]
        lo, hi = bounds[0], bounds[6]
        half = (hi - lo) / 2
        if min(half) <= 0:
            raise ValueError(f"Give {source.name} nonzero thickness on all axes.")
        if role in ("solid", "visual"):
            if len(mesh.materials) > 1:
                raise ValueError(f"Split {source.name} by material before exporting.")
            name = f"env_mesh_{i}"
            filename = f"{name}.obj"
            write_obj(directory / filename, mesh, scale)
            ET.SubElement(assets, "mesh", name=name, file=filename)
            rgba = obj.active_material.diffuse_color if obj.active_material else obj.color
            ET.SubElement(
                world,
                "geom",
                name=source.name,
                type="mesh",
                mesh=name,
                pos=numbers(pos),
                quat=numbers(rot),
                rgba=numbers(rgba),
                group="2",
                contype="0",
                conaffinity="0",
                density="0",
            )
        if role != "visual":
            kind = "box" if role == "solid" else role
            center = pos + rot @ ((lo + hi) / 2)
            ET.SubElement(
                world,
                "geom",
                name=source.name + "_collision",
                type=kind,
                pos=numbers(center),
                quat=numbers(rot),
                size=numbers(proxy_size(kind, half, source.name)),
                group="3",
            )
    ET.indent(xml)
    with (directory / "environment.xml").open("xb") as file:
        ET.ElementTree(xml).write(file, encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, required=True)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1 :])
    if args.out_dir.exists():
        raise FileExistsError(args.out_dir)
    args.out_dir.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.out_dir.parent) as tmp:
        root = Path(tmp) / "environment"
        root.mkdir()
        export(root)
        root.rename(args.out_dir)
