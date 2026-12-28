"""Blender background worker for mujoco_visual.py. Coordinates stay in metres, Z up."""

import json
from pathlib import Path
import sys

import bpy
from mathutils import Matrix
import numpy as np


def geometry(item, root):
    kind = item["kind"]
    x, y, z = item["size"]
    ops = bpy.ops.mesh
    if kind == "mesh":
        mesh = bpy.data.meshes.new(item["name"])
        with np.load(root / item["mesh"]) as arrays:
            mesh.from_pydata(arrays["vertices"].tolist(), [], arrays["faces"].tolist())
            if "uv" in arrays:
                uv = mesh.uv_layers.new()
                uv.data.foreach_set("uv", arrays["uv"].ravel())
            if "normals" in arrays:
                mesh.shade_smooth()
                mesh.normals_split_custom_set(arrays["normals"].reshape(-1, 3).tolist())
        # Blender disallows duplicate polygons found in some vendor meshes.
        before = len(mesh.polygons)
        if mesh.validate():
            print(
                f"{item['name']}: Blender repaired visual mesh ({before} -> {len(mesh.polygons)} faces)"
            )
        obj = bpy.data.objects.new(item["name"], mesh)
        bpy.context.collection.objects.link(obj)
        return obj
    if kind == "box":
        ops.primitive_cube_add(size=2)
        bpy.context.object.data.transform(Matrix.Diagonal((x, y, z, 1)))
    elif kind == "plane":
        ops.primitive_plane_add(size=2)
        bpy.context.object.data.transform(Matrix.Diagonal((x, y, 1, 1)))
    elif kind == "cylinder":
        ops.primitive_cylinder_add(vertices=64, radius=x, depth=2 * y)
        for face in bpy.context.object.data.polygons:
            face.use_smooth = len(face.vertices) == 4
    else:
        ops.primitive_uv_sphere_add(
            segments=48, ring_count=33 if kind == "capsule" else 32, radius=1
        )
        mesh = bpy.context.object.data
        if kind == "capsule":
            # An odd ring count leaves one row of faces crossing the equator.
            for v in mesh.vertices:
                sign = 1 if v.co.z > 0 else -1
                if abs(v.co.z) < 0.05:
                    v.co.z = 0
                    v.co.normalize()
                v.co *= x
                v.co.z += sign * y
        else:
            axes = (x, y, z) if kind == "ellipsoid" else (x, x, x)
            mesh.transform(Matrix.Diagonal((*axes, 1)))
        mesh.shade_smooth()
    return bpy.context.object


def shader(item):
    mat = bpy.data.materials.new(item["material"] or item["name"])
    if bpy.app.version < (5, 0, 0):
        mat.use_nodes = True
    tree = mat.node_tree
    bsdf = tree.nodes.get("Principled BSDF")
    mat.diffuse_color = item["rgba"]
    bsdf.inputs["Base Color"].default_value = item["rgba"]
    bsdf.inputs["Alpha"].default_value = item["rgba"][3]
    bsdf.inputs["Roughness"].default_value = item["roughness"]
    bsdf.inputs["Metallic"].default_value = item["metallic"]
    for i, (role, path) in enumerate(item["maps"].items()):
        tex = tree.nodes.new("ShaderNodeTexImage")
        tex.location = (-850, 280 - 340 * i)
        tex.image = bpy.data.images.load(path, check_existing=True)
        tex.image.colorspace_settings.name = "sRGB" if role == "color" else "Non-Color"
        source = tex.outputs["Color"]
        if role == "normal":
            normal = tree.nodes.new("ShaderNodeNormalMap")
            normal.location = (-480, tex.location.y)
            tree.links.new(source, normal.inputs["Color"])
            source = normal.outputs["Normal"]
        socket = "Base Color" if role == "color" else role.title()
        tree.links.new(source, bsdf.inputs[socket])
    return mat


def main(config):
    root = config.parent
    job = json.loads(config.read_text())
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system = "METRIC"
    materials = {}
    for item in job["objects"]:
        obj = geometry(item, root)
        obj.name = item["name"]
        obj["mujoco_body"] = item["body"]
        obj.matrix_world = (
            Matrix.Translation(item["pos"]) @ Matrix(item["rotation"]).to_4x4()
        )
        if item["maps"] and not obj.data.uv_layers:
            raise ValueError(f"UVs required for textured mesh: {obj.name}")
        key = json.dumps(
            [item[k] for k in ("material", "rgba", "roughness", "metallic", "maps")]
        )
        if key not in materials:
            materials[key] = shader(item)
        obj.data.materials.append(materials[key])
    bpy.context.view_layer.update()
    if job["save"]:
        scene = bpy.context.scene
        scene.render.resolution_x = job["width"]
        scene.render.resolution_y = job["height"]
        for name, view in job["views"].items():
            camera = bpy.data.cameras.new(name)
            camera.sensor_fit = "VERTICAL"
            span = view["top"] - view["bottom"]
            if view["ortho"]:
                camera.type = "ORTHO"
                camera.ortho_scale = span
            else:
                camera.lens = camera.sensor_height * view["near"] / span
            camera.clip_start, camera.clip_end = view["near"], view["far"]
            obj = bpy.data.objects.new(name, camera)
            scene.collection.objects.link(obj)
            forward = np.subtract(view["target"], view["eye"])
            up = view["up"]
            basis = Matrix([np.cross(forward, up), up, -forward]).transposed()
            obj.matrix_world = Matrix.Translation(view["eye"]) @ basis.to_4x4()
            if not scene.camera:
                scene.camera = obj
        bpy.ops.file.pack_all()
        bpy.ops.wm.save_as_mainfile(filepath=str(root / "scene.blend"))
    bpy.ops.export_scene.gltf(
        filepath=str(root / "scene.glb"),
        export_format="GLB",
        export_yup=True,
        export_animations=False,
        export_extras=True,
    )


if __name__ == "__main__":
    main(Path(sys.argv[sys.argv.index("--") + 1]))
