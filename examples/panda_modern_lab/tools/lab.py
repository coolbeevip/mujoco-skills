"""Author the open-front laboratory in metres. Run with Blender in background mode."""

import bpy, bmesh, sys
from pathlib import Path
from mathutils import Matrix
from math import pi, sin, cos

R = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).parent))
from blender_snapshot import shader

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"
bpy.context.preferences.filepaths.save_version = 0


def collection(name):
    global col
    col = bpy.data.collections.new(name)
    scene.collection.children.link(col)


def paint(name, hexcode, rough=0.46, metal=0, glow=0, folder=None):
    rgb = [(int(hexcode[i : i + 2], 16) / 255) ** 2.2 for i in (0, 2, 4)]
    maps = (
        {
            k: str(R / "materials" / folder / (k + ".jpg"))
            for k in ["color", "normal", "roughness"]
        }
        if folder
        else {}
    )
    m = shader(
        dict(material=name, rgba=rgb + [1], maps=maps, roughness=rough, metallic=metal)
    )
    if glow:
        p = m.node_tree.nodes.get("Principled BSDF")
        p.inputs["Emission Color"].default_value = (*rgb, 1)
        p.inputs["Emission Strength"].default_value = glow
    return m


cloud = paint("Ceramic | pearl", "D9E1E1", 0.31, 0.12)
milk = paint("Enamel", "F3F5F2", 0.27)
steel = paint("Anodized aluminium", "A6B4BE", 0.32, 0.42)
dark = paint("Graphite", "202C36", 0.38, 0.22)
black = paint("Nitrile", "10191F")
slate = paint("Blue steel", "324856", 0.38, 0.18)
navy = paint("Acoustic felt", "183039")
aqua = paint("Lagoon", "008995", 0.36)
orange = paint("Signal orange", "FF651C", 0.36)
screen = paint("Instrument glass", "0A1C2B", 0.15, 0.25)
glass = paint("Polarized pane", "5D879E", 0.13, 0.28)
glow = paint("Lightbox", "D0F8FF", glow=3)
cyan = paint("Cyan LED", "23E6E6", glow=2)
amber = paint("Amber LED", "FF8322", glow=1.6)
concrete = paint("ambientCG  Concrete034", "999C9D", folder="concrete")
oak = paint("Poly Haven  Wood Table 001", "87553C", folder="wood")


def make(name, data, loc, mat, role=None):
    o = bpy.data.objects.new(name, data)
    col.objects.link(o)
    o.location = loc
    o.data.materials.append(mat)
    o.color = mat.diffuse_color
    if role:
        o["mj_role"] = role
    return o


def box(name, loc, size, mat, b=0.0, role=None):
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1, calc_uvs=True)
    bm.transform(Matrix.Diagonal((*size, 1)))
    bm.to_mesh(mesh)
    bm.free()
    if mat in (oak, concrete):
        layer = mesh.uv_layers.new()
        for face in mesh.polygons:
            axis = max(range(3), key=lambda i: abs(face.normal[i]))
            for j in face.loop_indices:
                v = mesh.vertices[mesh.loops[j].vertex_index].co
                layer.data[j].uv = [
                    v[i] / (2.4 if mat == concrete else 1.25)
                    for i in range(3)
                    if i != axis
                ]
    o = make(name, mesh, loc, mat, role)
    if b:
        mod = o.modifiers.new("Machined radii", "BEVEL")
        mod.width = min(b, 0.46 * min(size))
        mod.segments = 3
        mod.harden_normals = True
    return o


def solid(n, loc, s, m, b=0.005):
    return box(n, loc, s, m, b, "solid")


def pin(n, loc, r, h, m, axis="z", vertices=24):
    mesh = bpy.data.meshes.new(n)
    bm = bmesh.new()
    bmesh.ops.create_cone(
        bm,
        cap_ends=True,
        cap_tris=False,
        segments=vertices,
        radius1=r,
        radius2=r,
        depth=h,
    )
    bm.to_mesh(mesh)
    bm.free()
    obj = make(n, mesh, loc, m)
    if axis == "y":
        obj.rotation_euler.x = pi / 2
    if axis == "x":
        obj.rotation_euler.y = pi / 2
    for p in mesh.polygons:
        p.use_smooth = len(p.vertices) == 4
    return obj


def line(n, points, r, mat):
    d = bpy.data.curves.new(n, "CURVE")
    d.dimensions = "3D"
    d.bevel_depth = r
    d.bevel_resolution = 1
    p = d.splines.new("POLY")
    p.points.add(len(points) - 1)
    for pt, co in zip(p.points, points):
        pt.co = (*co, 1)
    return make(n, d, (0, 0, 0), mat)


fontfile = Path("/System/Library/Fonts/Supplemental/DIN Alternate Bold.ttf")
font = (
    bpy.data.fonts.load(str(fontfile))
    if fontfile.exists()
    else bpy.data.fonts["Bfont Regular"]
)


def label(word, loc, h, m, flat=False):
    d = bpy.data.curves.new(word, "FONT")
    d.body = word
    d.font = font
    d.size = h
    d.align_y = "CENTER"
    d.align_x = "CENTER"
    d.extrude = min(0.001, h * 0.009)
    o = make(word, d, loc, m)
    if not flat:
        o.rotation_euler.x = pi / 2
    return o


collection("01   /   Architecture")
solid("floor", (0, 0, -0.06), (7.6, 7, 0.12), concrete, 0)
solid("rear_wall", (0, 2.84, 1.6), (7.6, 0.12, 3.2), cloud)
for s in (-1, 1):
    solid("sidewall", (s * 3.74, -0.35, 1.6), (0.12, 6.3, 3.2), cloud)
    box("Skirting", (s * 3.669, -0.35, 0.065), (0.025, 6.3, 0.13), slate)
    for j in range(7):
        y = -2.96 + j * 0.86
        box("Window frame", (s * 3.65, y, 1.87), (0.05, 0.855, 1.84), dark, 0.009)
        box("Glass", (s * 3.616, y, 1.88), (0.04, 0.79, 1.74), glass, 0.006)
        for h in [1.08, 1.14, 1.2, 2.57]:
            box("Frost band", (s * 3.59, y, h), (0.008, 0.79, 0.024), cloud)
    for z in (0.92, 2.83):
        box("Light channel", (s * 3.58, -0.35, z), (0.16, 6.3, 0.074), dark, 0.008)
        box("Linear LED", (s * 3.49, -0.35, z), (0.021, 6.3, 0.025), glow)
for i in range(-3, 4):
    box("Joint X", (i, 0, 0.0003), (0.004, 7, 0.0005), slate)
    box("Joint Y", (0, i, 0.0003), (7.36, 0.004, 0.0005), slate)
for s in (-1, 1):
    box("Walkway", (s * 1.26, 0, 0.0008), (0.045, 2.18, 0.001), aqua)
    box("Walkway", (0, s * 1.07, 0.0008), (2.52, 0.045, 0.001), aqua)
    for n in range(7):
        box("Tick", (s * 1.35, n * 0.05 - 0.85, 0.0007), (0.08, 0.025, 0.001), cloud)
for x in [-2.93, 2.93]:
    solid("column", (x, 2.62, 1.6), (0.24, 0.32, 3.2), milk, 0.015)
    box("LED", (x, 2.455, 1.8), (0.036, 0.012, 2.5), glow)
for i in range(15):
    x = (i - 7) * 0.37
    box("Liner", (x, 2.75, 1.58), (0.368, 0.042, 3.16), navy, 0.003)
for i in range(22):
    x = -2.69 + i * 0.047
    box("Timber slat", (x, 2.685, 1.57), (0.029, 0.08, 3.14), oak, 0.005)
for h in [1.01, 2.67]:
    box("Aluminium rail", (0, 2.64, h), (5.54, 0.105, 0.066), slate, 0.007)
    box("Light", (0, 2.577, h - 0.02), (5.51, 0.017, 0.017), glow)
for i in range(3):
    o = box(
        "Signal", (-1.36 + i * 0.117, 2.664, 2.09), (0.078, 0.065, 0.255), orange, 0.004
    )
    o.rotation_euler.y = 0.37
label("MOTION   LAB", (-0.215, 2.665, 2.09), 0.344, milk)
label(
    "R O B O T I C S      /      M A N I P U L A T I O N",
    (-0.255, 2.665, 1.81),
    0.069,
    cyan,
)
label("07", (2.18, 2.65, 2.05), 0.87, milk)
box("Divider", (1.39, 2.655, 2.05), (0.013, 0.03, 0.67), aqua)
collection("02   /   Instruments")
solid("cabinet", (0, 2.394, 0.431), (5.5, 0.67, 0.862), slate, 0.022)
solid("counter", (0, 2.365, 0.899), (5.55, 0.765, 0.074), oak, 0.01)
for i in range(10):
    x = (i - 4.5) * 0.546
    for z, h in [(0.268, 0.345), (0.54, 0.173), (0.735, 0.18)]:
        box(
            "Drawer",
            (x, 2.038, z),
            (0.532, 0.046, h),
            cloud if i not in [3, 4, 5, 6] else dark,
            0.009,
        )
        box("Pull", (x, 2.007, z + h * 0.32), (0.23, 0.025, 0.017), steel, 0.006)
    box("ID", (x + 0.18, 2.005, 0.72), (0.087, 0.01, 0.041), aqua, 0.002)
    label("0" + str(i), (x + 0.18, 1.997, 0.72), 0.033, milk)


def monitor(x, y, z, k):
    solid("display", (x, y, z), (0.71 * k, 0.059, 0.413 * k), dark, 0.017)
    box("LCD", (x, y - 0.032, z), (0.676 * k, 0.009, 0.376 * k), screen, 0.004)
    box("Status", (x, y - 0.039, z + 0.156 * k), (0.637 * k, 0.004, 0.01 * k), aqua)
    label(
        "PANDA    /    AXIS  TRACE",
        (x - 0.121 * k, y - 0.042, z + 0.12 * k),
        0.036 * k,
        milk,
    )
    for j in range(6):
        box(
            "Gridline",
            (x, y - 0.039, z + (0.077 - 0.043 * j) * k),
            (0.623 * k, 0.001, 0.0019),
            slate,
        )
        box(
            "Bar",
            (x + 0.238 * k, y - 0.044, z + (0.071 - 0.043 * j) * k),
            ((0.04 + 0.06 * abs(sin(1 + j * 2))) * k, 0.003, 0.017 * k),
            cyan if j != 2 else amber,
        )
    for j, m in enumerate([cyan, amber]):
        line(
            "Trace",
            [
                (
                    x + (-0.309 + i * 0.0045) * k,
                    y - 0.043,
                    z + (-0.03 + 0.075 * sin(0.107 * i + j) * cos(0.04 * i + j)) * k,
                )
                for i in range(100)
            ],
            0.0025 * k,
            m,
        )
    box("Stand", (x, y + 0.02, z - 0.234 * k), (0.075, 0.05, 0.217 * k), steel, 0.007)
    box("Foot", (x, y, z - 0.34 * k), (0.32 * k, 0.19 * k, 0.018 * k), dark, 0.006)


for x in (-1.98, 0.91):
    monitor(x, 2.30, 0.936 + 0.35 * 1.28, 1.28)
    box("Keyboard", (x, 2.102, 0.956), (0.485, 0.151, 0.027), dark, 0.01)
    for j in range(5):
        box("Keys", (x, 2.05 + 0.024 * j, 0.972), (0.45, 0.017, 0.008), slate, 0.003)
for x in (-1.17, 2.06):
    for i in range(2):
        z = 1.039 + i * 0.206
        solid("analyser", (x, 2.311, z), (0.53, 0.4, 0.201), cloud, 0.014)
        box("Scope", (x - 0.087, 2.104, z), (0.286, 0.02, 0.161), screen, 0.007)
        line(
            "Measured waveform",
            [
                (x - 0.21 + j * 0.0025, 2.092, z + 0.045 * sin(j * 0.26))
                for j in range(99)
            ],
            0.0025,
            cyan,
        )
        for j in range(3):
            pin(
                "Dial",
                (x + 0.108 + j * 0.053, 2.091, z + 0.025),
                0.022,
                0.038,
                dark,
                "y",
            )
            pin(
                "Lamp",
                (x + 0.108 + j * 0.053, 2.09, z - 0.038),
                0.009,
                0.025,
                amber if j == 1 else cyan,
                "y",
            )
for j in range(3):
    x = -0.16 + j * 0.178
    solid("case", (x, 2.39, 1.04), (0.166, 0.32, 0.2), aqua if j == 1 else steel, 0.014)
    box("Inset", (x, 2.225, 1.044), (0.089, 0.011, 0.028), dark, 0.004)
for s in [-1, 1]:
    x = s * 3.26
    solid("server", (x, 2.216, 1.106), (0.588, 0.77, 2.212), dark, 0.021)
    for j in range(12):
        z = 0.201 + j * 0.165
        box("Compute", (x, 1.82, z), (0.524, 0.036, 0.142), slate, 0.006)
        for n in range(5):
            box(
                "Louver",
                (x - 0.054, 1.797, z + (n - 2) * 0.021),
                (0.33, 0.014, 0.01),
                black,
            )
        pin(
            "Status", (x + 0.172, 1.796, z), 0.016, 0.02, amber if j == 3 else cyan, "y"
        )

collection("03   /   Robot island")
for x in (-0.716, 0.716):
    for y in (-0.368, 0.368):
        solid("bench_upright", (x, y, 0.378), (0.109, 0.108, 0.756), steel, 0.008)
        for s in (-1, 1):
            box(
                "Slot",
                (x + s * 0.026, y - 0.054, 0.39),
                (0.011, 0.003, 0.68),
                dark,
                0.001,
            )
            box(
                "Slot",
                (x + 0.055, y + s * 0.026, 0.39),
                (0.003, 0.011, 0.68),
                dark,
                0.001,
            )
        pin("Vibration isolator", (x, y, 0.028), 0.073, 0.056, black)
        pin("Foot ring", (x, y, 0.061), 0.065, 0.013, orange)
    solid("brace", (x, 0, 0.15), (0.083, 0.642, 0.071), dark, 0.003)
solid("plinth", (0, 0, 0.714), (1.584, 0.908, 0.132), dark, 0.014)
solid("top", (0, 0, 0.81), (1.68, 0.994, 0.060), cloud, 0.012)
solid("bed", (0, 0, 0.85), (1.49, 0.812, 0.020), steel, 0.004)
for s in (-1, 1):
    box("Gap", (0, s * 0.497, 0.799), (1.64, 0.001, 0.006), slate)
    box("Shoulder", (s * 0.812, 0, 0.842), (0.019, 0.946, 0.004), slate, 0.001)
    box("Trim", (s * 0.835, 0, 0.81), (0.012, 0.94, 0.029), slate, 0.003)
    for j in range(9):
        pin(
            "Fastener",
            (s * 0.781, (j - 4) * 0.102, 0.8403),
            0.007,
            0.001,
            black,
            vertices=8,
        )
for i in range(31):
    for j in range(17):
        x = (i - 15) * 0.046
        y = (j - 8) * 0.046
        if (x + 0.32) ** 2 + y * y < 0.11**2 or (x > 0.423 and y > 0.07):
            continue
        pin("Thread", (x, y, 0.86014), 0.0036, 0.00026, slate, vertices=12)
for i in range(81):
    box(
        "Scale",
        ((i - 40) * 0.017, -0.422, 0.8402),
        (0.00095, 0.018 if i % 5 == 0 else 0.008, 0.0002),
        dark,
    )
box("Fascia", (0, -0.457, 0.715), (1.51, 0.012, 0.097), slate, 0.004)
box("Status LED", (0, -0.465, 0.746), (1.48, 0.005, 0.006), cyan)
box("Maker plate", (-0.504, -0.47, 0.699), (0.401, 0.014, 0.058), dark, 0.006)
label("FRANKA   /   PANDA", (-0.504, -0.48, 0.7), 0.045, milk)
for i in range(5):
    pin("Socket", (0.35 + i * 0.052, -0.478, 0.70), 0.016, 0.033, black, "y")
    pin("Socket trim", (0.35 + i * 0.052, -0.496, 0.70), 0.008, 0.004, steel, "y")
box("Safety plate", (0.65, -0.48, 0.7), (0.095, 0.027, 0.086), orange, 0.008)
pin("Stop", (0.65, -0.516, 0.7), 0.030, 0.051, black, "y")
pin("Stop cap", (0.65, -0.543, 0.7), 0.038, 0.024, paint("Vermilion", "DC2523"), "y")
solid("tray", (0.562, 0.233, 0.867), (0.274, 0.266, 0.014), aqua, 0.004)
for s in (-1, 1):
    solid(
        "tray_side",
        (0.562 + s * 0.13, 0.233, 0.892),
        (0.014, 0.266, 0.036),
        aqua,
        0.004,
    )
    solid(
        "tray_lip",
        (0.562, 0.233 + s * 0.126, 0.892),
        (0.246, 0.014, 0.036),
        aqua,
        0.004,
    )
for i in range(6):
    x = 0.495 + 0.067 * (i % 3)
    y = 0.187 + (i // 3) * 0.086
    pin("Insert", (x, y, 0.895), 0.024, 0.042, black)
    pin("Collar", (x, y, 0.914), 0.025, 0.012, steel)
    pin("Bore", (x, y, 0.9205), 0.014, 0.001, slate)
solid(
    "inlay", (0.562, 0.233, 0.896), (0.19, 0.142, 0.044), dark, 0.003
).hide_render = True
bpy.data.objects["inlay"]["mj_role"] = "box"
for x in (-0.133, 0.36):
    for y in (-0.169, 0.169):
        box("Target", (x, y, 0.8604), (0.049, 0.006, 0.00045), orange)
        box(
            "Target",
            (
                x + (0.0215 if x > 0 else -0.0215),
                y + (-0.0215 if y > 0 else 0.0215),
                0.8604,
            ),
            (0.006, 0.049, 0.00045),
            orange,
        )
label("01    /    TEST FIELD", (0.11, -0.212, 0.8605), 0.029, dark, True)
label("07", (-0.614, -0.286, 0.8604), 0.084, dark, True)
# Optics station on the right side of the room
collection("04   /   Optical metrology")
solid("vision_base", (2.63, 0.29, 0.425), (1.08, 0.80, 0.85), slate, 0.024)
solid("vision_top", (2.63, 0.29, 0.88), (1.15, 0.88, 0.06), milk, 0.01)
for i in (-1, 1):
    solid("gantry", (2.63 + i * 0.467, 0.405, 1.26), (0.084, 0.134, 0.70), steel)
    box("Track", (2.63 + i * 0.467, 0.335, 1.26), (0.027, 0.006, 0.66), dark)
    box("Panel", (2.63 + 0.257 * i, -0.121, 0.431), (0.492, 0.029, 0.74), cloud, 0.011)
solid("bridge", (2.63, 0.405, 1.66), (1.05, 0.18, 0.104), dark)
solid("inspection_optics", (2.55, 0.281, 1.50), (0.186, 0.173, 0.315), aqua, 0.009)
pin("Objective", (2.55, 0.28, 1.291), 0.067, 0.104, black)
pin("Ring light", (2.55, 0.28, 1.24), 0.069, 0.014, glow)
box("Alignment mat", (2.55, 0.28, 0.919), (0.55, 0.407, 0.018), dark, 0.007)
for i in range(10):
    o = box("Grille", (2.63, -0.143, 0.14 + 0.025 * i), (0.282, 0.009, 0.009), dark)
# Left electronics bench
solid("test_desk", (-2.74, 0.08, 0.438), (0.8, 1.76, 0.876), cloud, 0.017)
solid("test_cap", (-2.74, 0.08, 0.91), (0.89, 1.82, 0.068), oak, 0.006)
for i in range(3):
    solid(
        "power_supply",
        (-2.76, -0.46 + i * 0.507, 1.137),
        (0.57, 0.47, 0.36),
        slate,
        0.018,
    )
    for j in range(8):
        box(
            "Vent",
            (-2.462, -0.46 + i * 0.507, 1.03 + j * 0.024),
            (0.026, 0.32, 0.011),
            black,
            0.002,
        )
    box("LED", (-2.456, -0.46 + i * 0.507, 1.26), (0.025, 0.305, 0.016), cyan)
bpy.context.view_layer.update()
# Keep lettering as geometry so the saved design has no system font dependency.
for ob in list(scene.objects):
    if ob.type == "FONT":
        mesh = bpy.data.meshes.new_from_object(
            ob.evaluated_get(bpy.context.evaluated_depsgraph_get())
        )
        new = bpy.data.objects.new(ob.name + " • outline", mesh)
        ob.users_collection[0].objects.link(new)
        new.matrix_world = ob.matrix_world
        bpy.data.objects.remove(ob, do_unlink=True)
if fontfile.exists():
    bpy.data.fonts.remove(font, do_unlink=True)
from wall_sign import install
install()
bpy.ops.file.pack_all()
bpy.ops.wm.save_as_mainfile(filepath=str(R / "laboratory.blend"))
from blender_to_mjcf import export

(R / "environment").mkdir(exist_ok=False)
export(R / "environment")
