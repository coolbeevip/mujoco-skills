"""Assemble the model and extract a MuJoCo snapshot. Run from any directory."""

from pathlib import Path
import xml.etree.ElementTree as ET
import sys, json, math
import numpy as np
import mujoco as mj
from mujoco_visual import snapshot

root = Path(__file__).resolve().parents[1]
out = Path(sys.argv[1]).resolve()
out.mkdir(exist_ok=True)
# Preserve the unmodified vendor assets, localize paths and the fixed mount.
robot = ET.parse(root / "panda/panda.xml").getroot()
robot.find("compiler").attrib.pop("meshdir")
for mesh in robot.findall("asset/mesh"):
    mesh.set("file", "panda/assets/" + mesh.get("file"))
robot.find("worldbody/body").set("pos", "-.32 0 .86")
hand = robot.find(".//body[@name='hand']")
ET.SubElement(hand, "site", name="tcp", pos="0 0 .1034", size=".001", rgba="0 0 0 0")
for name in ["left_finger", "right_finger"]:
    f = robot.find(f".//body[@name='{name}']")
    ET.SubElement(
        f, "site", name=name + "_tip", pos="0 0 .0445", size=".001", rgba="0 0 0 0"
    )
    for i, g in enumerate(f.findall("geom")[2:]):
        g.set("name", f"{name}_part_{i}")
kf = robot.find("keyframe")
robot.remove(kf)
ET.ElementTree(robot).write(root / "robot.xml", encoding="utf-8")
scene = ET.parse(root / "environment/environment.xml").getroot()
scene.set("model", "Motion Lab 07")
for mesh in scene.findall("asset/mesh"):
    mesh.set("file", "environment/" + mesh.get("file"))
scene.insert(0, ET.Element("include", file="robot.xml"))
world = scene.find("worldbody")
ET.SubElement(scene, "statistic", center="0 0 1.13", extent="1.65")
visual = ET.SubElement(scene, "visual")
ET.SubElement(visual, "global", azimuth="110", elevation="-18")
ET.SubElement(
    visual,
    "headlight",
    ambient=".35 .35 .35",
    diffuse=".43 .43 .43",
    specular=".14 .14 .14",
)
for i, x in enumerate([-1.1, 1.1]):
    ET.SubElement(
        world,
        "light",
        pos=f"{x} -.7 2.9",
        dir=f"{-x * 0.55} .35 -1",
        diffuse=".47 .47 .47",
        castshadow="true" if not i else "false",
    )
cube = ET.SubElement(world, "body", name="sample", pos=".157 0 .8852")
ET.SubElement(cube, "freejoint", name="sample_free")
ET.SubElement(
    cube,
    "geom",
    name="sample",
    type="box",
    size=".025 .025 .025",
    mass=".075",
    priority="1",
    solref=".006 1",
    solimp=".97 .99 .001",
    friction=".82 .004 .0001",
    rgba="1 .138 .008 1",
)
for k in kf:
    k.set("qpos", k.get("qpos") + " .157 0 .8852 1 0 0 0")
q = "0 -.22 0 -2.28 0 2.06 .78539816"
ET.SubElement(
    kf, "key", name="ready", qpos=q + " .04 .04 .157 0 .8852 1 0 0 0", ctrl=q + " 255"
)
scene.append(kf)
views = {}


def camera(name, eye, target, fovy):
    z = np.subtract(eye, target)
    z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    fmt = lambda v: " ".join(map(str, v))
    ET.SubElement(
        world, "camera", name=name, pos=fmt(eye), xyaxes=fmt([*x, *y]), fovy=str(fovy)
    )
    top = 0.035 * math.tan(math.radians(fovy * 0.5))
    views[name] = dict(
        eye=eye,
        target=target,
        up=y.tolist(),
        near=0.035,
        far=22,
        ortho=False,
        top=top,
        bottom=-top,
    )


camera("hero", [0.78, -2.83, 1.53], [0, 0, 1.215], 30)
camera("overview", [0.14, -3.87, 2.12], [0, 0.46, 1.04], 48)
camera("bench", [0.91, -2.28, 1.67], [0, 0, 1.165], 28)
camera("room", [1.26, -3.28, 2.28], [0, 0.45, 1.05], 49)
camera("detail", [0.58, -1.02, 1.39], [-0.055, 0, 1.164], 40)
camera("plan", [0, -0.001, 3.0], [0, 0, 0.86], 34)
ET.indent(scene)
ET.ElementTree(scene).write(root / "scene.xml", encoding="utf-8")
m = mj.MjModel.from_xml_path(str(root / "scene.xml"))
d = mj.MjData(m)
mj.mj_resetDataKeyframe(m, d, m.key("ready").id)
mj.mj_forward(m, d)
print(m.nbody, m.ngeom, m.njnt, m.nu, d.ncon, d.site("tcp").xpos)
print("contacts:", [(c.geom, c.dist) for c in d.contact])
objects = [o for o in snapshot(m, d, out, {}) if o["body"] != "world"]
print("rendering", len(objects), "dynamic or mounted visuals")
(out / "job.json").write_text(
    json.dumps(dict(views=views, width=1920, height=1200, objects=objects))
)
