"""Blender background worker. All pose and camera updates originate in MuJoCo."""

import json
from pathlib import Path
import sys
from urllib.parse import quote

import bmesh
import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from blender_snapshot import geometry, shader  # noqa: E402


def matrix(pos, rotation):
    return Matrix.Translation(pos) @ Matrix(rotation).to_4x4()


def finish(item):
    # Interpret display colors as sRGB. Texture color conversion is handled by Blender.
    color = [
        v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4 for v in item["rgba"][:3]
    ] + [item["rgba"][3]]
    mat = shader(dict(item, rgba=color))
    tree = mat.node_tree
    bsdf = tree.nodes["Principled BSDF"]
    if item["emission"]:
        bsdf.inputs["Emission Color"].default_value = color
        bsdf.inputs["Emission Strength"].default_value = item["emission"] * 2
    if item["repeat"]:
        coords = tree.nodes.new("ShaderNodeTexCoord")
        coords.location = (-1400, 200)
        scale = tree.nodes.new("ShaderNodeVectorMath")
        scale.location = (-1120, 200)
        scale.operation = "MULTIPLY"
        u, v = item["repeat"]
        scale.inputs[1].default_value = (u, v, v)
        tree.links.new(coords.outputs["Object" if item["uniform"] else "UV"], scale.inputs[0])
        for node in tree.nodes:
            if node.type == "TEX_IMAGE":
                if item["uniform"]:
                    node.projection = "BOX"
                tree.links.new(scale.outputs[0], node.inputs["Vector"])
    if item["repeat"] and "color" in item["maps"]:
        image = bsdf.inputs["Base Color"].links[0].from_node
        tint = tree.nodes.new("ShaderNodeMixRGB")
        tint.location = (-450, 220)
        tint.blend_type = "MULTIPLY"
        tint.inputs[0].default_value = 1
        tint.inputs[2].default_value = color
        tree.links.new(image.outputs["Color"], tint.inputs[1])
        tree.links.new(tint.outputs[0], bsdf.inputs["Base Color"])
    return mat


def assign(obj, item, cache):
    if item["maps"] and not item["uniform"] and not obj.data.uv_layers:
        raise ValueError(f"Missing UVs for {item['name']}")
    key = json.dumps(
        [
            item[k]
            for k in (
                "material",
                "rgba",
                "maps",
                "metallic",
                "roughness",
                "emission",
                "repeat",
                "uniform",
            )
        ]
    )
    if key not in cache:
        cache[key] = finish(item)
    if not obj.material_slots:
        obj.data.materials.append(None)
    slot = obj.material_slots[0]
    slot.link = "OBJECT"
    slot.material = cache[key]


def build(root, items, cache, bevel):
    objects, meshes = {}, {}
    # Construct each unit primitive before the scene grows. Repeated bpy.ops
    # calls otherwise update the whole dependency graph for every fastener.
    units = {}
    for kind in sorted({item["kind"] for item in items} - {"mesh", "capsule"}):
        obj = geometry(dict(kind=kind, size=[1, 1, 1]), root)
        units[kind] = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
    for item in items:
        key = item["mesh"] or (item["kind"], *item["size"])
        kind = item["kind"]
        if key not in meshes and kind in units:
            x, y, z = item["size"]
            scale = {"cylinder": (x, x, y), "sphere": (x, x, x), "plane": (x, y, 1)}
            mesh = units[kind].copy()
            mesh.transform(Matrix.Diagonal((*scale.get(kind, (x, y, z)), 1)))
            if bevel and kind in ("box", "cylinder"):
                radius = min(bevel, 0.15 * min(x, y, z if kind == "box" else x))
                bm = bmesh.new()
                bm.from_mesh(mesh)
                bm.normal_update()
                edges = [edge for edge in bm.edges if edge.calc_face_angle(0) > 0.7]
                bmesh.ops.bevel(
                    bm, geom=edges, offset=radius, segments=3, clamp_overlap=True, affect="EDGES"
                )
                bm.to_mesh(mesh)
                bm.free()
            meshes[key] = mesh
        if key not in meshes:
            obj = geometry(item, root)
            meshes[key] = obj.data
        else:
            obj = bpy.data.objects.new(item["name"], meshes[key])
            bpy.context.collection.objects.link(obj)
        obj.name = item["name"]
        obj["mujoco_body"] = item["body"]
        obj["mujoco_geom_id"] = item["id"]
        if kind == "box" and item["visual_only"]:
            thickness, width, _ = sorted(item["size"])
            if thickness <= 0.0003 and width > 40 * thickness:
                # Coplanar paint strips can shadow one another at intersections.
                obj.visible_shadow = False
        obj.rotation_mode = "QUATERNION"
        obj.matrix_world = matrix(item["pos"], item["rotation"])
        assign(obj, item, cache)
        objects[item["id"]] = obj
    return objects


def configure(scene, job):
    scene.unit_settings.system = "METRIC"
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = job["exposure"]
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    if job["renderer"] == "eevee":
        scene.render.engine = (
            "BLENDER_EEVEE_NEXT" if bpy.app.version < (5, 0, 0) else "BLENDER_EEVEE"
        )
        scene.eevee.taa_render_samples = job["samples"]
        return "EEVEE"
    scene.render.engine = "CYCLES"
    scene.cycles.samples = job["samples"]
    scene.cycles.use_denoising = True
    scene.cycles.device = "CPU"
    if sys.platform == "darwin" and not job["cpu"]:
        try:
            prefs = bpy.context.preferences.addons["cycles"].preferences
            prefs.compute_device_type = "METAL"
            prefs.refresh_devices()
            if any(d.type == "METAL" for d in prefs.devices):
                for device in prefs.devices:
                    device.use = device.type == "METAL"
                scene.cycles.device = "GPU"
                return "METAL"
        except (RuntimeError, TypeError, KeyError) as error:
            print(f"Metal unavailable, using CPU: {error}")
    return "CPU"


def light_rig(scene, job):
    """Presentation lighting scales with the scene, independent of the physics model."""
    world = bpy.data.worlds.new("Environment")
    world.color = (0.24, 0.27, 0.32)
    scene.world = world
    extent = job["extent"]
    for name, offset, strength, color in (
        ("Key", (-0.24, -0.18, 0.32), 7, (1.0, 0.96, 0.9)),
        ("Fill", (0.22, 0.15, 0.27), 3, (0.82, 0.91, 1.0)),
    ):
        light = bpy.data.lights.new(name, "AREA")
        light.energy = strength * extent**2
        light.color = color
        light.size = extent * 0.28
        obj = bpy.data.objects.new(name, light)
        scene.collection.objects.link(obj)
        obj.location = Vector(job["center"]) + extent * Vector(offset)
        obj.rotation_euler = Vector(offset).to_track_quat("Z", "Y").to_euler()


def set_camera(scene, obj, view):
    width, height = view["resolution"]
    (fx, _, cx), (_, fy, cy), _ = view["K"]
    ratio = fx / fy
    scene.render.resolution_x, scene.render.resolution_y = width, height
    scene.render.pixel_aspect_x = max(1, 1 / ratio)
    scene.render.pixel_aspect_y = max(1, ratio)
    cam = obj.data
    obj.rotation_mode = "QUATERNION"
    cam.sensor_fit = "VERTICAL"
    if view["projection"] == "orthographic":
        cam.type = "ORTHO"
        cam.ortho_scale = height / fy
    else:
        cam.lens = cam.sensor_height * fy / height
    cam.shift_x = (width / 2 - cx) / (height * ratio)
    cam.shift_y = (cy - height / 2) / height
    cam.clip_start, cam.clip_end = view["clip_m"]
    obj.matrix_world = matrix(view["position_m"], view["rotation_blender"])
    scene.camera = obj
    bpy.context.view_layer.update()

    # Independently project points across the frustum through Blender's camera.
    eye = Vector(view["position_m"])
    rotation = Matrix(view["rotation_RDF_to_world"])
    near, far = view["clip_m"]
    z = min(max(1, near * 2), (near + far) / 2)
    scale = 1 if cam.type == "ORTHO" else z
    errors = []
    for x in (0.1, 0.5, 0.9):
        for y in (0.1, 0.5, 0.9):
            point = eye + rotation @ Vector(
                ((width * x - cx) * scale / fx, (height * y - cy) * scale / fy, z)
            )
            u, v, _ = world_to_camera_view(scene, obj, point)
            errors.append(float(np.hypot((u - x) * width, (1 - v - y) * height)))
    if not np.isfinite(errors).all() or max(errors) > 0.1:
        raise ValueError(f"Camera {view['name']} projection error: {max(errors)} px")
    return max(errors)


def check_poses(objects, expected):
    actual = np.array([obj.matrix_world for obj in objects.values()])
    reference = np.array(list(expected.values()))
    position = float(np.max(np.linalg.norm(actual[:, :3, 3] - reference[:, :3], axis=1)))
    rotation = float(np.max(np.abs(actual[:, :3, :3] - reference[:, 3:].reshape(-1, 3, 3))))
    if not (position < 1e-4 and rotation < 1e-5):
        raise ValueError(
            f"Geom transform mismatch: {position} m, rotation element error {rotation}"
        )
    return dict(max_position_error_m=position, max_rotation_element_error=rotation)


def main(config):
    job = json.loads(config.read_text())
    out = Path(job["out"])
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    device = configure(scene, job)
    light_rig(scene, job)
    materials, cameras = {}, {}
    objects = build(config.parent, job["objects"], materials, job["bevel"])
    target = {item["id"]: item["pos"] + sum(item["rotation"], []) for item in job["objects"]}
    with (config.parent / "frames.jsonl").open() as stream, (out / "sync.jsonl").open("x") as log:
        for number, line in enumerate(stream):
            frame = json.loads(line)
            for i, pose in frame["poses"]:
                target[i] = pose
                objects[i].matrix_world = matrix(pose[:3], np.reshape(pose[3:], (3, 3)))
            for item in frame["materials"]:
                assign(objects[item["id"]], item, materials)
            bpy.context.view_layer.update()
            errors = check_poses(objects, target)
            for view in frame["cameras"]:
                name = view["name"]
                if name not in cameras:
                    obj = bpy.data.objects.new(name, bpy.data.cameras.new(name))
                    scene.collection.objects.link(obj)
                    cameras[name] = obj
                projection = set_camera(scene, cameras[name], view)
                png = None
                if not job["check_only"]:
                    png = f"{frame['frame']:06d}_{quote(name, safe='')}.png"
                    scene.render.filepath = str(out / png)
                    bpy.ops.render.render(write_still=True)
                    if not (out / png).is_file():
                        raise RuntimeError(f"Missing render {png}")
                row = dict(
                    frame=frame["frame"],
                    time_s=frame["time_s"],
                    camera=view,
                    geom_count=len(objects),
                    groups=job["groups"],
                    engine=scene.render.engine,
                    device=device,
                    samples=job["samples"],
                    image=png,
                    exposure=job["exposure"],
                    light_span_m=job["extent"],
                    bevel_m=job["bevel"],
                    max_projection_error_px=projection,
                    **errors,
                )
                log.write(json.dumps(row, allow_nan=False) + "\n")
                log.flush()
            if not number and job["save"]:
                scene.render.filepath = "//renders/"
                bpy.ops.file.pack_all()
                bpy.ops.wm.save_as_mainfile(filepath=str(out / "scene.blend"))


if __name__ == "__main__":
    main(Path(sys.argv[sys.argv.index("--") + 1]))
