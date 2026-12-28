"""Add posed Menagerie geometry and cameras to the source laboratory."""

import bpy, sys, json
from mathutils import Matrix, Vector
from pathlib import Path

R = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(R / "tools"))
from blender_snapshot import geometry, shader

job = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
config = json.loads((job / "job.json").read_text())
bpy.context.preferences.filepaths.save_version = 0
scene = bpy.context.scene
scene.render.resolution_x = config["width"]
scene.render.resolution_y = config["height"]
robot = bpy.data.collections.new("05   /   Franka Panda")
scene.collection.children.link(robot)
materials = {}
for item in config["objects"]:
    obj = geometry(item, job)
    for coll in list(obj.users_collection):
        coll.objects.unlink(obj)
    robot.objects.link(obj)
    obj.name = item["body"] + "  /  " + item["name"]
    obj["mj_body"] = item["body"]
    obj.matrix_world = (
        Matrix.Translation(item["pos"]) @ Matrix(item["rotation"]).to_4x4()
    )
    key = item["material"] or item["name"]
    if key == "black":
        item["rgba"] = [0.028, 0.036, 0.042, 1]
    if key == "white":
        item["rgba"] = [0.84, 0.88, 0.92, 1]
    item["roughness"] = 0.30
    if key not in materials:
        materials[key] = shader(item)
    obj.data.materials.append(materials[key])
    if key == "sample":
        bevel = obj.modifiers.new("Corner radius", "BEVEL")
        bevel.width = 0.002
        bevel.segments = 3
bpy.data.objects["inlay"].hide_set(True)
for name, c in config["views"].items():
    cam = bpy.data.cameras.new(name)
    cam.sensor_fit = "VERTICAL"
    cam.lens = cam.sensor_height * c["near"] / (2 * c["top"])
    obj = bpy.data.objects.new(name, cam)
    scene.collection.objects.link(obj)
    obj.location = c["eye"]
    obj.rotation_euler = (
        (Vector(c["target"]) - obj.location).to_track_quat("-Z", "Y").to_euler()
    )
    if name == "bench":
        scene.camera = obj
# Light the editable scene for viewport inspection. Filament uses its own light rig.
for loc, energy in [((1, -1, 3.9), 240), ((-2, 0.8, 3.4), 160)]:
    l = bpy.data.lights.new("Ceiling softbox", "AREA")
    l.energy = energy
    l.shape = "DISK"
    l.size = 2.4
    obj = bpy.data.objects.new("Ceiling softbox", l)
    scene.collection.objects.link(obj)
    obj.location = loc
for screen in bpy.data.screens:
    for area in screen.areas:
        if area.type == "VIEW_3D":
            space = area.spaces.active
            space.region_3d.view_perspective = "CAMERA"
            space.shading.color_type = "MATERIAL"
            space.overlay.show_overlays = False
bpy.context.view_layer.update()
if not config.get("contact"):
    bpy.ops.wm.save_as_mainfile(filepath=str(R / "panda_lab.blend"))
bpy.ops.export_scene.gltf(
    filepath=str(job / "scene.glb"),
    export_format="GLB",
    export_yup=True,
    export_apply=True,
    export_animations=False,
    export_extras=False,
    use_renderable=True,
)
