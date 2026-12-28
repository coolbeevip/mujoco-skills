"""Raised project credit on the rear acoustic panel, in metres."""

from pathlib import Path
import bpy
from mathutils import Vector

ADDRESS = "github.com/coolbeevip/mujoco-skills"
ROOT = Path(__file__).resolve().parents[1]


def install():
    subtitle = next(
        ob for ob in bpy.context.scene.objects if ob.name.startswith("R O B O T I C S")
    )
    subtitle.location.x = -0.215
    subtitle.location.z = 1.883
    collection = subtitle.users_collection[0]
    finish = bpy.data.materials["Ceramic | pearl"]
    face = bpy.data.curves.new("Repository lettering", "FONT")
    face.body = ADDRESS
    face.size = 0.105
    face.resolution_u = 6
    face.align_x = "CENTER"
    face.align_y = "CENTER"
    font_path = Path("/System/Library/Fonts/Supplemental/DIN Alternate Bold.ttf")
    if font_path.is_file():
        face.font = bpy.data.fonts.load(str(font_path))
    text = bpy.data.objects.new("Repository lettering", face)
    collection.objects.link(text)
    path = ROOT / "tools/mark-github-24.svg"
    before = set(bpy.data.objects)
    bpy.ops.import_curve.svg(filepath=str(path))
    (icon,) = set(bpy.data.objects) - before
    icon.data.dimensions = "2D"
    icon.data.resolution_u = 7
    icon.data.fill_mode = "BOTH"
    for spline in icon.data.splines:
        spline.use_cyclic_u = True
    bpy.context.view_layer.update()

    def mount(source, name, width, center):
        bounds = list(map(Vector, source.bound_box))
        scale = width / (max(p.x for p in bounds) - min(p.x for p in bounds))
        source.data.extrude = 0.0025 / scale
        bpy.context.view_layer.update()
        mesh = bpy.data.meshes.new_from_object(
            source.evaluated_get(bpy.context.evaluated_depsgraph_get())
        )
        mid = sum(bounds, Vector()) / 8
        for v in mesh.vertices:
            x, y, z = (v.co - mid) * scale
            v.co = (x, -z, y)
        mesh.update()
        mesh.materials.clear()
        mesh.materials.append(finish)
        obj = bpy.data.objects.new(name, mesh)
        collection.objects.link(obj)
        obj.location = (center, 2.705, 1.744)
        obj["project_url"] = "https://" + ADDRESS
        print(
            name,
            "width",
            width,
            "height",
            max(v.co.z for v in mesh.vertices) - min(v.co.z for v in mesh.vertices),
        )
        bpy.data.objects.remove(source, do_unlink=True)

    badge = 0.094
    gap = 0.032
    width = 1.385
    left = -0.215 - (badge + gap + width) / 2
    svg_collection = icon.users_collection[0]
    font = face.font
    mount(text, ADDRESS, width, left + badge + gap + width / 2)
    mount(icon, "GitHub | Octicons", badge, left + badge / 2)
    if not svg_collection.objects and svg_collection != collection:
        bpy.data.collections.remove(svg_collection)
    if font_path.is_file():
        bpy.data.fonts.remove(font, do_unlink=True)
    bpy.context.view_layer.update()


if __name__ == "__main__":
    bpy.context.preferences.filepaths.save_version = 0
    install()
    bpy.ops.wm.save_as_mainfile(
        filepath=str(ROOT / "laboratory.blend"), relative_remap=False
    )
