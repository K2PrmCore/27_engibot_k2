"""Create a separate colcon source workspace. This command does not build or run ROS."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import yaml

BASELINE = "299d6d2d6ee3da572138d7fd7c64ed828390b78d"
XACRO = "{http://www.ros.org/wiki/xacro}"
ET.register_namespace("xacro", XACRO[1:-1])
PLUGIN = "engibot_guarded_hardware_reference/"
RECEIVER = [
    "LICENSE", "include/serial_driver/codec.hpp",
    "include/serial_driver/native_serial_port.hpp", "include/serial_driver/codec/et08_decoder.hpp",
    "src/native_serial_port.cpp", "src/codec/et08_decoder.cpp",
]
REF = {
    "serial_driver": "253da65e56052913ec2ca6921f8e0d5e49459e4611b0905ae02588b61cbb0a6a",
    "robot_interface": "7310e1588bc36d4a9b6d586f1162e931fdd023eff8544c0b2fa91a9ba92afb1a",
    "yesense_ros2/yesense_interface": "b29bebe67db5165edead999cf8e045a5bfb8de6bd4347cf23d3079acdb7f1d1a",
    "yesense_ros2/yesense_std_ros2": "ca607e0678f683b904453af610debc11077467241a30adcf460636e825dc234d",
    "yesense_ros2/serial_ros2": "2ec839c331d482616cce99d8627e394b3ac9351f49ed9605b911e6ba6db56777",
}
PACKAGES = (
    "Controller/core/engibot_operator_reference",
    "Controller/core/engibot_robot_control_reference",
    "Controller/lib/engibot_arm_model_reference",
    "Hardware/engibot_guarded_hardware_reference",
    "Description/engibot_robot_description_reference",
    "Bringup/engibot_robot_bringup_reference",
)
DRIVER = (
    "include/engibot_hardware/devices/can_device_interface.hpp",
    "include/engibot_hardware/devices/dm_motor_interface.hpp",
    "include/engibot_hardware/transport/SocketCAN_FD.hpp",
    "include/engibot_hardware/transport/can_io_result.hpp",
    "src/devices/dm_motor_interface.cpp",
    "src/transport/SocketCAN_FD.cpp",
)
FORMAL_DESCRIPTION = "src/Description/engibot_description"
ARM_INERTIAS = "src/Controller/lib/arm_dynamics/config/engibot_arm_dynamic_config.yaml"
MODULES = ("front_left", "rear_left", "rear_right", "front_right")
COMMAND_FIELDS = ("position", "velocity", "effort", "kp", "kd", "enable")
STATE_FIELDS = ("position", "velocity", "effort", "feedback_age", "error_label")


def pinned_file(repo, name):
    content = (repo / name).read_bytes()
    upstream = subprocess.check_output(["git", "-C", str(repo), "show", f"{BASELINE}:{name}"])
    if content != upstream:
        raise ValueError(f"{name} differs from the inspected {BASELINE}; review it before staging")
    return content


def files_in(directory):
    return sorted(
        file.relative_to(directory).as_posix() for file in directory.rglob("*")
        if file.is_file() and not any(part.startswith(".") for part in file.relative_to(directory).parts)
    )


def ref_sources(ref, name):
    directory = ref / name
    sources = {}
    digest = sha256()
    for path in sorted(RECEIVER if name == "serial_driver" else files_in(directory)):
        data = (directory / path).read_bytes()
        sources[path] = data
        digest.update(path.encode() + b"\x00")
        digest.update(sha256(data).digest())
    if digest.hexdigest() != REF[name]:
        raise ValueError(f"The local ref package {name} differs from the inspected copy")
    return sources


def write_files(directory, sources):
    for name, data in sources.items():
        path = directory / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)


def add_param(parent, name, value):
    ET.SubElement(parent, "param", {"name": name}).text = str(value)


def motor_groups(formal):
    groups = {}
    for system, mechanism in (("Swerve", "swerve"), ("Gimbal", "gimbal"), ("Arm", "arm")):
        control = ET.fromstring(formal[f"urdf/{mechanism}_control.xacro"]).find(".//ros2_control")
        bus = control.find("./hardware/xacro:unless/param[@name='can_port']", {"xacro": XACRO[1:-1]}).text
        motors = []
        for element in control.findall(XACRO + "motor_joint"):
            motor = dict(element.attrib)
            motor["name"] = motor["name"].removeprefix("${prefix}")
            motors.append(motor)
        groups[system] = (bus, motors)
    return groups


def control_description(groups, ranges):
    robot = ET.Element("robot")
    macro = ET.SubElement(robot, XACRO + "macro",
        {"name": "reference_control", "params": "use_mock can_fd feedback_timeout_ms"})
    for system, (bus, motors) in groups.items():
        block = ET.SubElement(macro, "ros2_control", {"name": system, "type": "system"})
        hardware = ET.SubElement(block, "hardware")
        mock = ET.SubElement(hardware, XACRO + "if", {"value": "${use_mock}"})
        ET.SubElement(mock, "plugin").text = PLUGIN + "MockSystem"
        real = ET.SubElement(hardware, XACRO + "unless", {"value": "${use_mock}"})
        ET.SubElement(real, "plugin").text = PLUGIN + "GuardedCanSystem"
        add_param(real, "can_port", bus)
        add_param(real, "can_fd", "${can_fd}")
        add_param(real, "feedback_timeout_ms", "${feedback_timeout_ms}")
        for motor in motors:
            joint = ET.SubElement(block, "joint", {"name": motor["name"]})
            for name in COMMAND_FIELDS:
                add_param(ET.SubElement(joint, "command_interface", {"name": name}), "initial_value", "0.0")
            for name in STATE_FIELDS:
                ET.SubElement(joint, "state_interface", {"name": name})
            for name in ("slave_id", "master_id", "direction", "motor_type"):
                add_param(joint, name, motor.get(name, "1"))
            add_param(joint, "gear_ratio", motor.get("gear_ratio", "1.0"))
            for name, value in ranges[motor["motor_type"]].items():
                add_param(joint, name, value)
    return robot


def arm_dynamics(formal):
    macro = ET.fromstring(formal["urdf/arm.xacro"]).find(f"./{XACRO}macro[@name='arm']")
    robot = ET.Element("robot", {"name": "engibot_k2_arm_dynamics"})
    for name in ["base_link", *(f"link_{i}" for i in range(1, 7))]:
        link = macro.find(f"./link[@name='${{prefix}}{name}']")
        model_link = ET.SubElement(robot, "link", {"name": name})
        model_link.append(link.find("inertial"))
    for i in range(1, 7):
        joint = macro.find(f"./joint[@name='${{prefix}}joint_{i}']")
        if joint.attrib["type"] != "revolute":
            raise ValueError("The fixed-base dynamics model requires six revolute joints")
        for element in joint.iter():
            for name, value in element.attrib.items():
                element.set(name, value.removeprefix("${prefix}"))
        robot.append(joint)
    return robot


def geometry_parameters(formal, groups):
    macro = ET.fromstring(formal["urdf/swerve.xacro"]).find(f"./{XACRO}macro[@name='swerve_chassis']")
    x, y, radii = [], [], []
    for module in MODULES:
        steer = macro.find(f"./joint[@name='{module}_steer2dummy_joint']")
        mx, my, _ = map(float, steer.find("origin").attrib["xyz"].split())
        if steer.find("axis").attrib["xyz"] != "0 0 1":
            raise ValueError("Unexpected steering axis")
        wheel = macro.find(f"./joint[@name='{module}_wheel2steer_joint']")
        if wheel.find("axis").attrib["xyz"] != "0 1 0":
            raise ValueError("Unexpected rolling axis")
        collision = macro.find(f"./link[@name='{module}_wheel']/collision/geometry/cylinder")
        radii.append(float(collision.attrib["radius"]))
        x.append(mx)
        y.append(my)
    if len(set(radii)) != 1:
        raise ValueError("The controller expects a common traction-wheel radius")
    joints = [motor["name"] for _, devices in groups.values() for motor in devices]
    order = [*(f"{name}_wheel2steer_joint" for name in MODULES),
             *(f"{name}_steer2dummy_joint" for name in MODULES), "gimbal_yaw_joint",
             *(f"joint_{i}" for i in range(1, 7)), "effector_joint"]
    if joints != order:
        raise ValueError("Formal k2 motor order has changed")
    return {"engibot_robot_reference": {"ros__parameters": {
        "joints": joints, "module_x": x, "module_y": y, "wheel_radius": radii[0],
    }}}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("workspace", help="New directory outside k2 and ref")
    parser.add_argument("--repo", type=Path, default=Path(__file__).resolve().parents[5])
    parser.add_argument("--ref", type=Path, default=Path("/home/k2tok3/myk/27_engibot_ref/ros2_ws/src"))
    parser.add_argument("--with-yesense", action="store_true")
    parser.add_argument("--with-gazebo", action="store_true")
    args = parser.parse_args()
    repo, ref = args.repo.resolve(), args.ref.resolve()
    workspace = Path(args.workspace).expanduser().resolve()
    if workspace.exists() or workspace.is_relative_to(repo) or workspace.is_relative_to(ref):
        parser.error("Use a new workspace outside both source projects")
    formal_files = subprocess.check_output([
        "git", "-C", str(repo), "ls-tree", "-rz", "--name-only", BASELINE, FORMAL_DESCRIPTION,
    ]).decode().split("\x00")
    formal = {name.removeprefix(FORMAL_DESCRIPTION + "/"): pinned_file(repo, name)
              for name in formal_files if name}
    driver = {name: pinned_file(repo, "src/Hardware/engibot_hardware/" + name) for name in DRIVER}
    inertias = pinned_file(repo, ARM_INERTIAS)
    reference = {
        name: ref_sources(ref, name) for name in
        ("serial_driver", "robot_interface", "yesense_ros2/yesense_interface")
    }
    if args.with_yesense:
        for name in ("yesense_ros2/serial_ros2", "yesense_ros2/yesense_std_ros2"):
            reference[name] = ref_sources(ref, name)
    groups = motor_groups(formal)
    ranges = yaml.safe_load(formal["urdf/config/dm_motor_params.yaml"])
    control = control_description(groups, ranges)
    dynamics = arm_dynamics(formal)
    geometry = geometry_parameters(formal, groups)
    if args.with_gazebo:
        from stage_gazebo import stage_assets
        gazebo = stage_assets(formal, groups, geometry, (repo /
            "src/Bringup/refactor_reference/engibot_robot_bringup_reference/config/mock.yaml").read_bytes(),
            XACRO, MODULES, COMMAND_FIELDS, STATE_FIELDS)
    ET.indent(control)
    ET.indent(dynamics)

    source_space = workspace / "src"
    source_space.mkdir(parents=True, exist_ok=False)
    for entry in PACKAGES:
        layer, package = entry.rsplit("/", 1)
        original = repo / "src" / layer / "refactor_reference" / package
        shutil.copytree(original, source_space / package)
    write_files(source_space / "engibot_description", formal)
    write_files(source_space / "engibot_guarded_hardware_reference/driver_baseline", driver)
    write_files(source_space / "engibot_operator_reference/receiver_baseline", reference.pop("serial_driver"))
    for package, contents in reference.items():
        write_files(source_space / Path(package).name, contents)
    output = source_space / "engibot_robot_description_reference"
    write_files(output, {
        "urdf/control.generated.xacro": ET.tostring(control, encoding="utf-8", xml_declaration=True),
        "urdf/arm_dynamics.urdf": ET.tostring(dynamics, encoding="utf-8", xml_declaration=True),
        "config/arm_inertias.yaml": inertias,
        "config/geometry.generated.yaml": yaml.safe_dump(geometry).encode(),
    })
    if args.with_gazebo:
        package = "engibot_gazebo_reference"
        shutil.copytree(repo / "src/Bringup/refactor_reference" / package, source_space / package)
        write_files(source_space / package, gazebo)
    print(f"Created {source_space}; no packages were built or started")


if __name__ == "__main__":
    main()
