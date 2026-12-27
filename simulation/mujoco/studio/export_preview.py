"""Export the installed K2 and RMUC 2027 visuals for MuJoCo Studio."""

import argparse
import math
import os
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from preview_model import OUTPUT, live_xml
import xacro


HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "launch"))
from suspension import apply_suspension

MAX_FACES = 200_000  # Same binary STL limit as ViewerMeshes in viewer_model.cpp.


def share(package):
    return Path(get_package_share_directory(package))


def mesh_parts(path):
    """Only write the parts that cannot be loaded from the installed STL directly."""
    with path.open("rb") as stream:
        header = stream.read(80)
        faces, = struct.unpack("<I", stream.read(4))
        if not faces or path.stat().st_size != 84 + 50 * faces:
            raise ValueError(f"无效的二进制 STL：{path}")
        if faces <= MAX_FACES:
            yield path
            return
        parts = (faces + MAX_FACES - 1) // MAX_FACES
        for index in range(parts):
            count = faces // parts + int(index < faces % parts)
            part = OUTPUT / f"{path.stem}__part_{index}.stl"
            with part.open("wb") as out:
                out.write(header + struct.pack("<I", count))
                out.write(stream.read(50 * count))
            yield part


def origin(node):
    pose = node.find("origin")
    if pose is None:
        return {"pos": "0 0 0", "euler": "0 0 0"}
    return {"pos": pose.get("xyz", "0 0 0"), "euler": pose.get("rpy", "0 0 0")}


def chassis_height(links, joints):
    # Same zero-pose wheel tangency as add_mobile_base in robot_model.cpp.
    heights = []
    for corner in ("front_left", "rear_left", "rear_right", "front_right"):
        wheel = corner + "_wheel"
        collision = links[wheel].find("collision")
        radius = float(collision.find("geometry/cylinder").attrib["radius"])
        offsets = (joints[corner + "_steer"], joints[wheel], collision)
        heights.append(radius - sum(float(origin(n)["pos"].split()[2]) for n in offsets))
    if max(heights) - min(heights) > 1e-9:
        raise ValueError("车轮接触高度不一致")
    return heights[0]


def add_motion(body, link, joint):
    # Only the WSL model steps physics. Studio still needs inertias for moving bodies.
    inertia = link.find("inertial")
    pose = origin(inertia)
    if any(map(float, pose["euler"].split())):
        raise ValueError(f"惯性坐标系有旋转，需先转换惯量：{link.attrib['name']}")
    matrix = inertia.find("inertia").attrib
    ET.SubElement(body, "inertial", pos=pose["pos"], mass=inertia.find("mass").attrib["value"],
                  fullinertia=" ".join(matrix[k] for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")))
    if joint is None:
        ET.SubElement(body, "freejoint", name="chassis_free_joint")
    elif joint.attrib["type"] in ("continuous", "revolute", "prismatic"):
        kind = "slide" if joint.attrib["type"] == "prismatic" else "hinge"
        ET.SubElement(body, "joint", name=joint.attrib["name"], type=kind,
                      axis=joint.find("axis").attrib["xyz"])
    else:
        raise ValueError(f"不支持的关节：{joint.attrib['name']}")


def attach_cameras(world, base, spawn, height):
    # Keep the preview framing at spawn, then follow the chassis instead of the arena.
    x, y, z, yaw = spawn
    for name in ("focus", "k2", "front"):
        node = world.find(f"*[@name='{name}']")
        px, py, pz = map(float, node.attrib["pos"].split())
        dx, dy = px - x, py - y
        c, s = math.cos(yaw), math.sin(yaw)
        node.set("pos", f"{c*dx + s*dy} {-s*dx + c*dy} {pz - z - height}")
        world.remove(node)
        base.append(node)


def add_robot(asset, world, spawn, live, suspension):
    source = share("engibot_mujoco") / "urdf/engibot_mujoco.urdf.xacro"
    doc = xacro.process_file(str(source))
    apply_suspension(doc, suspension)
    robot = ET.fromstring(doc.toxml())
    links = {link.attrib["name"]: link for link in robot.findall("link")}
    joints = {j.find("child").attrib["link"]: j for j in robot.findall("joint")}
    chassis = robot.find("ros2_control/hardware/param[@name='chassis_link']").text
    x, y, z, yaw = spawn
    height = chassis_height(links, joints)
    base = ET.SubElement(world, "body", name=chassis, euler=f"0 0 {yaw}",
                         pos=f"{x} {y} {z + height}")
    bodies = {chassis: base}
    meshes = {}
    materials = {"wheel": "tyre", "dummy_link": "slate", "link_3": "slate",
                 "link_5": "slate", "steer": "amber", "link_1": "amber", "link_6": "amber"}

    def body(name):
        if name not in bodies:
            joint = joints[name]
            parent = body(joint.find("parent").attrib["link"])
            bodies[name] = ET.SubElement(parent, "body", name=name, **origin(joint))
        return bodies[name]

    for name, link in links.items():
        parent = body(name)
        joint = joints.get(name)
        if live and (name == chassis or joint.attrib["type"] != "fixed"):
            add_motion(parent, link, joint)
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            package, relative = mesh.attrib["filename"].removeprefix("package://").split("/", 1)
            path = share(package) / relative
            scale = mesh.get("scale", "1 1 1")
            if (path, scale) not in meshes:
                parts = []
                for part in mesh_parts(path):
                    key = f"k2_{len(meshes)}_{part.stem}"
                    ET.SubElement(asset, "mesh", name=key, scale=scale,
                                  file=os.path.relpath(part, OUTPUT))
                    parts.append(key)
                meshes[path, scale] = parts
            for part in meshes[path, scale]:
                ET.SubElement(parent, "geom", mesh=part, **origin(visual),
                              material=materials.get(path.stem, "alloy"))
    if live:
        attach_cameras(world, base, spawn, height)


def add_arena(asset, world, scene):
    visuals = ET.parse(scene / "visual.xml")
    for mat in visuals.findall("materials/material"):
        ET.SubElement(asset, "material", name=mat.attrib["name"], rgba=mat.attrib["rgba"],
                      metallic="0.08", roughness="0.59")
    for mesh in visuals.findall("meshes/mesh"):
        name = mesh.attrib["name"]
        path = scene / mesh.attrib["file"]
        ET.SubElement(asset, "mesh", name=name, file=os.path.relpath(path, OUTPUT))
        material = mesh.attrib["material"]
        if mesh.get("component") == "ground" and material == "rmuc_v00":
            material = "floor"
        geom = ET.SubElement(world, "geom", name=name, mesh=name, material=material,
                             pos=mesh.get("pos", "0 0 0"), quat=mesh.get("quat", "1 0 0 0"))
        if material != "floor" and "rgba" in mesh.attrib:
            geom.set("rgba", mesh.attrib["rgba"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="为 Windows 实时视图保留活动关节")
    parser.add_argument("--suspension", choices=("rigid", "gas"), default="rigid")
    args = parser.parse_args()
    if args.suspension == "gas" and not args.live:
        parser.error("气弹簧预览需要 --live")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    scene = share("engibot_worlds") / "scenes/rmuc_2027"
    pose = ET.parse(scene / "scene.xml").find("spawn")
    spawn = tuple(float(pose.attrib[key]) for key in ("x", "y", "z", "yaw"))
    x, y, z, _ = spawn
    preview = ET.parse(HERE / "preview.xml")
    asset, world = preview.find("asset"), preview.find("worldbody")
    focus = f"{x} {y} {z + 0.53}"
    preview.find("statistic").set("center", focus)
    world.find("body[@name='focus']").set("pos", focus)
    world.find("camera[@name='k2']").set("pos", f"{x + 1.87} {y - 1.12} {z + 1.22}")
    world.find("camera[@name='front']").set("pos", f"{x - 1.65} {y - 1.72} {z + 1.14}")
    for name in ("key", "rim"):
        light = world.find(f"light[@name='{name}']")
        dx, dy, dz = map(float, light.attrib["dir"].split())
        light.set("pos", f"{x - dx} {y - dy} {z - dz}")
    add_arena(asset, world, scene)
    add_robot(asset, world, spawn, args.live, args.suspension)
    ET.indent(preview, space="    ")
    path = live_xml(args.suspension) if args.live else OUTPUT / "rmuc_2027.xml"
    preview.write(path, encoding="utf-8", xml_declaration=True)
    print(path)


if __name__ == "__main__":
    main()
