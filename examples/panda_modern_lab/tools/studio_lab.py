"""Run in Blender with laboratory.blend. Build a visual variant of scene.xml for Studio 4."""
from collections import defaultdict
from pathlib import Path
from xml.etree import ElementTree as ET

import bpy

root = Path(__file__).resolve().parents[1]
directory = root / "studio"
directory.mkdir(exist_ok=True)
scene = ET.parse(root / "scene.xml")
asset = scene.find("asset")
world = scene.find("worldbody")
graph = bpy.context.evaluated_depsgraph_get()


def vec(values):
    return " ".join(f"{v:.8g}" for v in values)


def export(path, objects):
    offset = 0
    corner = 0
    with path.open("w") as out:
        for obj in objects:
            ev = obj.evaluated_get(graph)
            mesh = ev.to_mesh()
            mesh.calc_loop_triangles()
            mat = ev.matrix_world
            normals = mat.to_3x3().inverted().transposed()
            for v in mesh.vertices:
                print("v", vec(mat @ v.co), file=out)
            uv = mesh.uv_layers.active
            for j, n in enumerate(mesh.corner_normals):
                print("vt", vec(uv.data[j].uv) if uv else "0 0", file=out)
                print("vn", vec((normals @ n.vector).normalized()), file=out)
            for tri in mesh.loop_triangles:
                print("f", *(f"{v+offset+1}/{i+corner+1}/{i+corner+1}"
                             for v, i in zip(tri.vertices, tri.loops)), file=out)
            offset += len(mesh.vertices)
            corner += len(mesh.loops)
            ev.to_mesh_clear()


groups = defaultdict(list)
for obj in bpy.context.scene.objects:
    if obj.type in {"MESH", "FONT", "CURVE"} and not obj.hide_render:
        groups[obj.active_material].append(obj)

for index, (material, objects) in enumerate(groups.items()):
    name = f"finish_{index}"
    bsdf = material.node_tree.nodes.get("Principled BSDF").inputs
    family = {"ambientCG  Concrete034": "concrete", "Poly Haven  Wood Table 001": "wood"}.get(material.name)
    rgba = "1 1 1 1" if family else vec([c**(1/2.2) for c in material.diffuse_color])
    properties = ET.SubElement(asset, "material", name=name, rgba=rgba,
        metallic=str(bsdf["Metallic"].default_value), roughness=str(bsdf["Roughness"].default_value),
        emission=str(min(1, bsdf["Emission Strength"].default_value * .35)))
    if family:
        for layer in ("color", "roughness", "normal"):
            tex = f"{family}_{layer}"
            attrs = dict(colorspace="sRGB") if layer == "color" else {}
            ET.SubElement(asset, "texture", name=tex, type="2d", file=f"studio/{tex}.png", **attrs)
            ET.SubElement(properties, "layer", role="rgb" if layer == "color" else layer, texture=tex)
    trim = []
    for obj in objects:
        if obj.get("mj_role"):
            geom = world.find(f"geom[@name='{obj.name}']")
            assert geom is not None and geom.get("group") == "2", obj.name
            geom.attrib.pop("rgba", None)
            geom.set("material", name)
        else:
            trim.append(obj)
    if trim:
        path = directory / f"{name}.obj"
        export(path, trim)
        ET.SubElement(asset, "mesh", name=name, file=f"studio/{path.name}", inertia="shell")
        ET.SubElement(world, "geom", name="detail_"+name, type="mesh", mesh=name, material=name,
                      group="2", density="0", contype="0", conaffinity="0")
    print(name, material.name, rgba, len(trim))

for light in list(world.findall("light")):
    world.remove(light)
ET.SubElement(world, "light", type="directional", pos="-2 -3 4", dir=".4 .65 -1",
              intensity="80000", diffuse="1 .98 .94", castshadow="true")
ET.SubElement(world, "light", type="directional", pos="2 -2 3", dir="-.8 .6 -.45",
              intensity="35000", diffuse=".79 .9 1", castshadow="false")
scene.find("visual/headlight").set("diffuse", ".65 .68 .72")
ET.indent(scene, space="  ")
scene.write(root / "scene.studio.xml", encoding="unicode")
