"""Add passive suspension to the expanded R2 URDF shared by physics and Studio."""

import math
from pathlib import Path

import yaml


CONFIG = Path(__file__).resolve().parents[1] / "urdf/config/suspension.yaml"
CORNERS = ("front_left", "rear_left", "rear_right", "front_right")


def numbers(values):
    return " ".join(str(value) for value in values)


def child(parent, tag, **attributes):
    node = parent.ownerDocument.createElement(tag)
    for name, value in attributes.items():
        node.setAttribute(name, str(value))
    parent.appendChild(node)
    return node


def split_inertia(steer, carriage, side, config):
    """Remove the moving group from the aggregate at q=0, including parallel axes."""
    upper = steer.getElementsByTagName("inertial")[0]
    origin = upper.getElementsByTagName("origin")[0]
    mass = upper.getElementsByTagName("mass")[0]
    tensor = upper.getElementsByTagName("inertia")[0]
    total = float(mass.getAttribute("value"))
    moving = config["moving_mass_kg"]
    fixed = total - moving
    if not 0 < moving < total:
        raise ValueError("随动件质量必须小于转向节总质量且大于零")
    signs = (side, side, 1)
    lower_com = [s * x for s, x in zip(signs, config["moving_com_m"], strict=True)]
    com = list(map(float, origin.getAttribute("xyz").split()))
    upper_com = [(total * x - moving * y) / fixed for x, y in zip(com, lower_com)]
    origin.setAttribute("xyz", numbers(upper_com))
    mass.setAttribute("value", str(fixed))
    lower = child(carriage, "inertial")
    child(lower, "origin", xyz=numbers(lower_com))
    child(lower, "mass", value=moving)
    lower_tensor = child(lower, "inertia")
    delta = [x - y for x, y in zip(upper_com, lower_com)]
    squared = sum(x * x for x in delta)
    for key, value in zip(("ixx", "ixy", "ixz", "iyy", "iyz", "izz"),
                          config["moving_inertia_kg_m2"], strict=True):
        i, j = ("xyz".index(axis) for axis in key[1:])
        value *= signs[i] * signs[j]
        shift = fixed * moving / total * ((squared if i == j else 0) - delta[i] * delta[j])
        lower_tensor.setAttribute(key, str(value))
        tensor.setAttribute(key, str(float(tensor.getAttribute(key)) - value - shift))


def apply_suspension(doc, mode):
    if mode == "rigid":
        return
    if mode != "gas":
        raise ValueError(f"未知悬挂模式 {mode}")
    config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    robot = doc.documentElement
    links = {link.getAttribute("name"): link for link in robot.getElementsByTagName("link")}
    joints = {j.getAttribute("name"): j for j in robot.childNodes if j.nodeName == "joint"}

    # q is travel along a unit slide. Two gas springs act in parallel per wheel.
    slope = config["front_dx_dz"]
    axis_z = 1 / math.hypot(1, slope)
    ratio = axis_z * config["compression_per_z"]
    stiffness = 2 * ratio**2 * config["stiffness_n_m"]
    damping = 2 * ratio**2 * config["damping_ns_m"]
    preload = 2 * ratio * config["preload_n"]
    lower = -config["droop_m"] / axis_z
    upper = config["bump_m"] / axis_z
    if not (lower < 0 < upper and stiffness > 0 and damping >= 0 and preload + stiffness * lower > 0):
        raise ValueError("检查悬挂行程、刚度、阻尼及完全伸展时的剩余预载")
    hardware = robot.getElementsByTagName("hardware")[0]
    param = child(hardware, "param", name="suspension_spring")
    param.appendChild(doc.createTextNode(numbers((stiffness, -preload / stiffness))))

    for prefix in CORNERS:
        side = 1 if prefix.startswith("front") else -1
        steer = prefix + "_steer"
        name = prefix + "_suspension"
        wheel = joints[prefix + "_wheel2steer_joint"]
        parent = wheel.getElementsByTagName("parent")[0]
        if parent.getAttribute("link") != steer:
            raise ValueError(f"{prefix} 轮组与 R2 结构不符")
        carriage = child(robot, "link", name=name)
        split_inertia(links[steer], carriage, side, config)
        slide = child(robot, "joint", name=name + "_joint", type="prismatic")
        child(slide, "parent", link=steer)
        child(slide, "child", link=name)
        child(slide, "axis", xyz=numbers((side * slope * axis_z, 0, axis_z)))
        child(slide, "limit", lower=lower, upper=upper, effort=0, velocity=0)
        child(slide, "dynamics", damping=damping)
        parent.setAttribute("link", name)
