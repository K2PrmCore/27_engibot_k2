"""Generate simulation-only assets from the same pinned k2 model as mock and CAN."""
import math
import xml.etree.ElementTree as ET

import yaml


def solid_inertia(link, mass, principal, center="0 0 0"):
    inertial = ET.Element("inertial")
    ET.SubElement(inertial, "origin", xyz=center, rpy="0 0 0")
    ET.SubElement(inertial, "mass", value=str(mass))
    ixx, iyy, izz = principal
    ET.SubElement(inertial, "inertia", ixx=str(ixx), iyy=str(iyy), izz=str(izz),
                  ixy="0", ixz="0", iyz="0")
    link.insert(0, inertial)


def cylinder_inertia(link, mass, radius, length, axis):
    axial = mass * radius ** 2 / 2
    radial = mass * (3 * radius ** 2 + length ** 2) / 12
    principal = [radial] * 3
    principal[axis] = axial
    solid_inertia(link, mass, principal)


def stage_assets(formal, groups, geometry, mock_profile, xacro, modules, command_fields, state_fields):
    arm = ET.fromstring(formal["urdf/arm.xacro"])
    arm_macro = arm.find(f"./{xacro}macro[@name='arm']")
    # Formal effector has no mass or shape; keep its DOF but do not invent a gripper contact.
    cylinder_inertia(arm_macro.find("./link[@name='${prefix}effector']"), 0.05, 0.015, 0.02, 2)
    for mesh in arm.iter("mesh"):
        uri = mesh.attrib["filename"]
        if not uri.startswith("package://engibot_description/"):
            raise ValueError(f"Unexpected arm mesh URI {uri}")
        resource = uri.removeprefix("package://engibot_description/")
        if resource not in formal:
            raise ValueError(f"Missing pinned arm mesh {resource}")
        # Gazebo native file lookup uses the installed description, not cwd or Fuel.
        mesh.set("filename", "file://$(find engibot_description)/" + resource)

    chassis = ET.fromstring(formal["urdf/swerve.xacro"])
    chassis_macro = chassis.find(f"./{xacro}macro[@name='swerve_chassis']")
    radii, axle_heights = [], []
    for module in modules:
        steer = chassis_macro.find(f"./link[@name='{module}_steer']")
        wheel = chassis_macro.find(f"./link[@name='{module}_wheel']")
        wheel_joint = chassis_macro.find(f"./joint[@name='{module}_wheel2steer_joint']")
        steer_cylinder = steer.find("./collision/geometry/cylinder")
        wheel_geometry = wheel.find("./collision/geometry")
        wheel_cylinder = wheel_geometry.find("cylinder")
        radius = float(wheel_cylinder.attrib["radius"])
        cylinder_inertia(steer, 0.6, float(steer_cylinder.attrib["radius"]),
                         float(steer_cylinder.attrib["length"]), 2)
        cylinder_inertia(wheel, 0.35, radius, float(wheel_cylinder.attrib["length"]), 1)
        wheel_geometry.remove(wheel_cylinder)
        ET.SubElement(wheel_geometry, "sphere", radius=str(radius))
        surface = ET.SubElement(chassis_macro, "gazebo", reference=f"{module}_wheel")
        ET.SubElement(surface, "mu1").text = "0.8"
        ET.SubElement(surface, "mu2").text = "0.8"
        # Accept only the pinned model's additive radius + standoff expression.
        xyz = wheel_joint.find("origin").attrib["xyz"].split()
        offset = xyz[-1].removeprefix("${-(").removesuffix(")}")
        axle_radius, standoff = map(float, offset.split("+"))
        if xyz[:2] != ["0", "0"] or not math.isclose(axle_radius, radius):
            raise ValueError(f"Unexpected axle origin for {module}")
        radii.append(radius)
        axle_heights.append(axle_radius + standoff)
    if len(set(radii)) != 1 or len(set(axle_heights)) != 1:
        raise ValueError("The four wheels must have one contact radius and axle height")

    model = ET.Element("robot")
    root_macro = ET.SubElement(model, xacro + "macro", name="gazebo_chassis_root")
    root = ET.SubElement(root_macro, "link", name="dummy_link")
    geom = geometry["engibot_robot_reference"]["ros__parameters"]
    length = max(geom["module_x"]) - min(geom["module_x"])
    width = max(geom["module_y"]) - min(geom["module_y"])
    thickness = 0.06
    mass = 8.0
    center = "0 0 -0.01"
    solid_inertia(root, mass, tuple(mass * pair / 12 for pair in
                                  (width ** 2 + thickness ** 2, length ** 2 + thickness ** 2,
                                   length ** 2 + width ** 2)), center)
    for shape in ("visual", "collision"):
        box = ET.SubElement(root, shape)
        ET.SubElement(box, "origin", xyz=center, rpy="0 0 0")
        ET.SubElement(ET.SubElement(box, "geometry"), "box",
                      size=f"{length} {width} {thickness}")

    profile = yaml.safe_load(mock_profile)
    parameters = profile["engibot_robot_reference"]["ros__parameters"]
    parameters["mock"] = False
    parameters["gimbal"].update(imu_topic="/engibot_gazebo/imu", imu_frame="base_link",
                                imu_sign=1.0, imu_offset=0.0, imu_timeout_s=0.15)
    # Zero CAN scaling/calibration transfer. This profile works in URDF joint coordinates.
    names = geom["joints"]
    if parameters["joint_scale"] != [1.0] * len(names) or parameters["joint_zero"] != [0.0] * len(names):
        raise ValueError("Gazebo profile requires direct URDF position and velocity")
    # Simulation torque ceilings in N m. Arm and effector are also bounded by formal URDF.
    sim_limits = [2.0] * 4 + [2.5] * 4 + [3.0] + parameters["arm"]["max_effort"] + [1.0]
    arm_limits = {
        joint.attrib["name"].removeprefix("${prefix}"): float(joint.find("limit").attrib["effort"])
        for joint in arm_macro.findall("joint")
    }

    control_macro = ET.SubElement(model, xacro + "macro", name="gazebo_joint_interfaces")
    control = ET.SubElement(control_macro, "ros2_control", name="GazeboV3", type="system")
    hardware = ET.SubElement(control, "hardware")
    ET.SubElement(hardware, "plugin").text = "engibot_gazebo_reference/MitSimSystem"
    devices = [motor["name"] for _, motors in groups.values() for motor in motors]
    if devices != names or len(devices) != len(sim_limits):
        raise ValueError("Gazebo backend must use the same ordered 16 joints as v3")
    for name, effort in zip(devices, sim_limits):
        joint = ET.SubElement(control, "joint", name=name)
        ET.SubElement(joint, "param", name="sim_effort_limit").text = str(
            min(effort, arm_limits.get(name, effort)))
        for field in command_fields:
            command = ET.SubElement(joint, "command_interface", name=field)
            ET.SubElement(command, "param", name="initial_value").text = "0.0"
        for field in state_fields:
            ET.SubElement(joint, "state_interface", name=field)

    result = {}
    for filename, tree in (("arm.physics.generated.xacro", arm),
                           ("swerve.physics.generated.xacro", chassis),
                           ("backend.generated.xacro", model)):
        ET.indent(tree)
        result["urdf/" + filename] = ET.tostring(tree, encoding="utf-8", xml_declaration=True)
    result["config/gazebo.generated.yaml"] = yaml.safe_dump(profile).encode()
    result["config/spawn_z.generated.txt"] = f"{axle_heights[0] + radii[0] + 0.005:.6f}\n".encode()
    return result
