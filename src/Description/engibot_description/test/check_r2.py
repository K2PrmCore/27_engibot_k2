"""Static R2 acceptance. No ROS nodes, simulation or generated files."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import struct
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import xacro


PACKAGE = Path(__file__).resolve().parents[1]
CORNERS = ("front_left", "rear_left", "rear_right", "front_right")
WHEELS = [name + "_wheel2steer_joint" for name in CORNERS]
STEERS = [name + "_steer2dummy_joint" for name in CORNERS]
ARM = [f"joint_{i}" for i in range(1, 7)]
MOBILE = WHEELS + STEERS + ["gimbal_yaw_joint"] + ARM
LIFT = 0.12738268941546586
CAD_FROM_BODY = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])


def expand(file="engobot_urdf.xacro", backend="hardware"):
    # Resolve $(find engibot_description) in the source tree before installation.
    with patch("ament_index_python.packages.get_package_share_directory", return_value=str(PACKAGE)):
        doc = xacro.process_file(str(PACKAGE / "urdf" / file), mappings={"backend": backend})
    return ET.fromstring(doc.toxml())


def named(root, path):
    elements = root.findall(path)
    result = {element.get("name"): element for element in elements}
    assert len(result) == len(elements)
    return result


def vector(node, key="xyz", default="0 0 0"):
    return np.fromstring(node.get(key, default) if node is not None else default, sep=" ")


def origin(node):
    frame = np.eye(4)
    local = node.find("origin")
    frame[:3, :3] = Rotation.from_euler("xyz", vector(local, "rpy")).as_matrix()
    frame[:3, 3] = vector(local)
    return frame


def fk(robot, q, root="dummy_link"):
    frames = {root: np.eye(4)}
    pending = named(robot, "joint")
    while pending:
        count = len(pending)
        for name, joint in list(pending.items()):
            parent = joint.find("parent").get("link")
            child = joint.find("child").get("link")
            if parent not in frames:
                continue
            assert child not in frames
            frame = frames[parent] @ origin(joint)
            if joint.get("type") != "fixed":
                axis = vector(joint.find("axis"))
                assert abs(np.linalg.norm(axis) - 1) < 1e-14
                frame[:3, :3] = frame[:3, :3] @ Rotation.from_rotvec(axis * q[name]).as_matrix()
            frames[child] = frame
            del pending[name]
        assert len(pending) < count
    assert frames.keys() == named(robot, "link").keys()
    return frames


def bodies(robot, frames):
    result = {}
    for name, link in named(robot, "link").items():
        node = link.find("inertial")
        if node is None:
            continue
        mass = float(node.find("mass").get("value"))
        tensor = node.find("inertia")
        inertia = np.array([[float(tensor.get("i" + min(i, j) + max(i, j)))
                             for j in "xyz"] for i in "xyz"])
        principal = np.linalg.eigvalsh(inertia)
        assert mass > 0 and principal[0] > 0 and principal[0] + principal[1] >= principal[2]
        frame = frames[name] @ origin(node)
        rotation = frame[:3, :3]
        result[name] = (mass, frame[:3, 3], rotation @ inertia @ rotation.T)
    return result


def combine(parts):
    mass = sum(m for m, _, _ in parts)
    com = sum(m * p for m, p, _ in parts) / mass
    inertia = np.zeros((3, 3))
    for m, p, tensor in parts:
        d = p - com
        inertia += tensor + m * (d @ d * np.eye(3) - np.outer(d, d))
    return mass, com, inertia


def groups(parts):
    upper = {"base_link", *(f"link_{i}" for i in range(1, 7))}
    return {
        "full": combine(list(parts.values())),
        "chassis_with_wheels": combine([p for name, p in parts.items() if name not in upper]),
        "yaw_with_arm": combine([p for name, p in parts.items() if name in upper]),
    }


def compare_parts(actual, expected):
    assert actual.keys() == expected.keys()
    errors = np.zeros(3)
    for name, (mass, com, inertia) in actual.items():
        m, p, tensor = expected[name]
        errors = np.maximum(errors, [abs(mass - m), np.linalg.norm(com - p),
                                    np.max(np.abs(inertia - tensor))])
    assert max(errors) < 1e-11, errors
    return errors


def check_interfaces(robot, expected):
    joints = named(robot, "joint")
    active = set(MOBILE if "dummy_link" in named(robot, "link") else ARM)
    hardware = "effector_joint" in expected
    if hardware:
        active.add("effector_joint")
    assert {n for n, j in joints.items() if j.get("type") != "fixed"} == active
    controls = named(robot, "ros2_control/joint")
    assert list(controls) == expected
    reversed_axes = ["joint_1"] if hardware else ARM
    if hardware:
        systems = named(robot, "ros2_control")
        for system, port, axes, first_id in [
                ("Swerve", "can0", WHEELS + STEERS, 1),
                ("Gimbal", "can0", ["gimbal_yaw_joint"], 9),
                ("Arm", "can1", ARM + ["effector_joint"], 1)]:
            control = systems[system]
            assert control.findtext("hardware/plugin") == "engibot_hardware/EngibotHardwareSystem"
            assert control.findtext("hardware/param[@name='can_port']") == port
            assert list(named(control, "joint")) == axes
            for slave_id, name in enumerate(axes, first_id):
                joint = controls[name]
                assert int(joint.findtext("param[@name='slave_id']"), 0) == slave_id
                assert int(joint.findtext("param[@name='master_id']"), 0) == 0x10 + slave_id
    for name, joint in controls.items():
        assert set(named(joint, "command_interface")) == {
            "position", "velocity", "effort", "kp", "kd", "enable"}
        assert set(named(joint, "state_interface")) == {
            "position", "velocity", "effort", "feedback_age", "error_label"}
        params = {p.get("name"): p.text for p in joint.findall("param")}
        assert float(params["zero_offset_rad"]) == 0
        assert int(params["direction"]) == (-1 if name in reversed_axes else 1), name
        continuous = joints[name].get("type") == "continuous" if hardware else True
        assert params["position_continuous"].lower() == str(continuous).lower(), name
        assert float(params["gear_ratio"]) == (0.821 if name in WHEELS else 1)
    for name in active - {"effector_joint"}:
        joint = joints[name]
        axis = [0, 1, 0] if name in WHEELS else [0, 0, -1 if name == "joint_1" else 1]
        np.testing.assert_array_equal(vector(joint.find("axis")), axis)
        if name in ARM:
            assert joint.get("type") == "revolute"
            limit = joint.find("limit")
            assert float(limit.get("lower")) < 0 < float(limit.get("upper"))
        else:
            assert joint.get("type") == "continuous" and joint.find("limit") is None
    print(len(controls), "controlled axes,", len(robot.findall("ros2_control/joint/command_interface")),
          "commands,", len(robot.findall("ros2_control/joint/state_interface")), "states")


def check_wheels(robot, frames):
    links = named(robot, "link")
    for corner, x, y in zip(CORNERS, (1, -1, -1, 1), (1, 1, -1, -1)):
        steer = frames[corner + "_steer"]
        name = corner + "_wheel"
        wheel = frames[name]
        np.testing.assert_allclose(steer[:3, 3], [x * 0.180, y * 0.185, 0.065 - LIFT],
                                   atol=1e-14, rtol=0)
        np.testing.assert_allclose(steer[:3, :3].T @ (wheel[:3, 3] - steer[:3, 3]),
                                   [x * 0.000278860090972, 0, 0], atol=1e-14, rtol=0)
        collision, = links[name].findall("collision")
        cylinder = collision.find("geometry/cylinder")
        frame = wheel @ origin(collision)
        np.testing.assert_allclose(frame[:3, 2], wheel[:3, 1], atol=1e-14)
        assert float(cylinder.get("radius")) == 0.065 and float(cylinder.get("length")) == 0.025
        assert abs(frame[2, 3] + LIFT - float(cylinder.get("radius"))) < 1e-14


def meshes(robot):
    paths = {}
    for name, link in named(robot, "link").items():
        if link.find("visual") is None:
            continue
        visual, = link.findall("visual")
        uri = visual.find("geometry/mesh").get("filename")
        assert uri.startswith("package://engibot_description/meshes/0920_r2/")
        paths[name] = PACKAGE / uri.split("/", 3)[3]
    assert len(paths) == 16 and len(set(paths.values())) == 10
    assert sum(path.stat().st_size for path in set(paths.values())) == 55441740
    faces = {}
    for path in set(paths.values()):
        with path.open("rb") as stream:
            stream.seek(80)
            faces[path], = struct.unpack("<I", stream.read(4))
        assert path.stat().st_size == 84 + 50 * faces[path]
    assert sum(faces[p] for p in paths.values()) == 1379190
    return paths


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compare_frames(actual, expected):
    assert actual.keys() == expected.keys()
    delta = np.array([value - expected[name] for name, value in actual.items()])
    error = np.max(np.linalg.norm(delta[:, :3, 3], axis=1)), np.max(np.abs(delta[:, :3, :3]))
    assert max(error) < 1e-11, error
    return error


def visuals(robot, frames):
    return {name: frames[name] @ origin(link.find("visual"))
            for name, link in named(robot, "link").items() if link.find("visual") is not None}


def check_cad(parts, baseline):
    def reference(section):
        return {k: (v["reference"]["kg"], np.array(v["reference"]["com_m"]),
                    np.array(v["reference"]["J_com_kg_m2"])) for k, v in baseline[section].items()}

    r = CAD_FROM_BODY
    cad = {k: (m, r @ c, r @ t @ r.T) for k, (m, c, t) in parts.items()}
    print("CAD link errors (kg, m, kg m²)", compare_parts(cad, reference("links")))
    print("CAD group errors", compare_parts(groups(cad), reference("groups")))


def compare_sources(robot, paths, exports, report):
    baseline = json.loads(report.read_text())
    urdf = exports / "ros2_r2/urdf/engibot_0920.urdf"
    assert sha256(urdf) == baseline["urdf_sha256"]
    source = ET.parse(urdf).getroot()
    light = exports / "ros2_r2_visual_light"
    manifest = {p: h for h, p in (row.split() for row in (light / "SHA256SUMS").read_text().splitlines())}
    for path in ["urdf/engibot_0920_visual_light.urdf", "validation/metrics.json"]:
        assert sha256(light / path) == manifest[path]
    visual = ET.parse(light / "urdf/engibot_0920_visual_light.urdf").getroot()
    metrics = json.loads((light / "validation/metrics.json").read_text())
    for path in set(paths.values()):
        key = "meshes/" + path.name
        assert sha256(path) == sha256(light / key) == manifest[key] == metrics["runtime"][key]
    for name, path in paths.items():
        source_visual = named(visual, "link")[name].find("visual")
        mesh = source_visual.find("geometry/mesh")
        actual = named(robot, "link")[name].find("visual")
        assert Path(mesh.get("filename")).name == path.name
        np.testing.assert_array_equal(vector(mesh, "scale", "1 1 1"),
                                      vector(actual.find("geometry/mesh"), "scale", "1 1 1"))
        assert source_visual.find("material") is None and actual.find("material") is None
    joints = named(robot, "joint")
    assert joints.keys() == named(source, "joint").keys()
    for name, joint in named(source, "joint").items():
        actual = joints[name]
        assert actual.get("type") == joint.get("type")
        for tag in ("parent", "child"):
            assert actual.find(tag).attrib == joint.find(tag).attrib
        np.testing.assert_allclose(origin(actual), origin(joint), atol=1e-12, rtol=0)
        np.testing.assert_allclose(vector(actual.find("axis")), vector(joint.find("axis")), atol=1e-14)
        if name in ARM:
            for key, value in joint.find("limit").attrib.items():
                assert float(actual.find("limit").get(key)) == float(value)
    local = dict.fromkeys(named(robot, "link"), np.eye(4))
    print("Local errors", compare_parts(bodies(robot, local), bodies(source, local)))
    assert len(baseline["poses"]) == len(metrics["poses"]) == 3
    for pose, light_pose in zip(baseline["poses"], metrics["poses"]):
        q = pose["angles"]
        assert q == light_pose["angles"] and set(q) == set(MOBILE)
        for name in ARM:
            limit = joints[name].find("limit")
            assert float(limit.get("lower")) <= q[name] <= float(limit.get("upper"))
        frames = fk(robot, q)
        ref = fk(source, q)
        check_wheels(robot, frames)
        parts = bodies(robot, frames)
        expected = bodies(source, ref)
        print("Pose", pose["id"], "FK", compare_frames(frames, ref),
              "visual", compare_frames(visuals(robot, frames), visuals(visual, fk(visual, q))),
              "groups", compare_parts(groups(parts), groups(expected)))
        if pose["id"] == 1:
            check_cad(parts, baseline)
            print("Assembly, dummy_link", groups(parts)["full"])


def check_pinocchio(arm, poses):
    import pinocchio as pin

    model = pin.buildModelFromXML(ET.tostring(arm, encoding="unicode"))
    assert model.nq == model.nv == 6 and list(model.names)[1:] == ARM
    data = model.createData()
    max_fk = max_gravity = 0.0
    for q in poses:
        frames = fk(arm, q, "base_link")
        parts = bodies(arm, frames)
        angles = np.array([q[n] for n in ARM], dtype=float)
        pin.framesForwardKinematics(model, data, angles)
        for name, frame in frames.items():
            actual = data.oMf[model.getFrameId(name, pin.BODY)].homogeneous
            max_fk = max(max_fk, np.max(np.abs(actual - frame)))
        # Independent d(sum(m*g*z))/dq using the downstream centres of mass.
        expected = []
        for i, name in enumerate(ARM, 1):
            pose = frames[f"link_{i}"]
            axis = pose[:3, :3] @ vector(named(arm, "joint")[name].find("axis"))
            descendants = (parts[f"link_{j}"] for j in range(i, 7))
            expected.append(sum(9.81 * m * np.cross(axis, p - pose[:3, 3])[2]
                                for m, p, _ in descendants))
        actual = pin.computeGeneralizedGravity(model, data, angles)
        max_gravity = max(max_gravity, np.max(np.abs(actual - expected)))
    assert max(max_fk, max_gravity) < 1e-11
    print("Pinocchio nq=nv=6, max FK / gravity error", max_fk, max_gravity)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pinocchio", action="store_true")
    parser.add_argument("--exports", type=Path)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    if bool(args.exports) != bool(args.report):
        parser.error("supply both --exports and --report for source comparison")

    robot = expand(backend="mujoco")
    arm = expand("engibot_arm_dynamic.urdf.xacro")
    test = expand("engibot_arm_mujoco.urdf.xacro")
    hardware = expand()
    assert list(named(hardware, "ros2_control")) == ["Swerve", "Gimbal", "Arm"]
    assert named(hardware, "joint")["effector_joint"].get("type") == "continuous"
    assert len(named(robot, "link")) == 19 and len(named(robot, "joint")) == 18
    for model, controls in [(robot, MOBILE), (hardware, MOBILE + ["effector_joint"]),
                            (expand(backend="gazebo"), []), (arm, []), (test, ARM)]:
        check_interfaces(model, controls)
        for tag in ("link", "joint"):
            common = named(robot, tag)
            for name, node in named(model, tag).items():
                if name != "effector_joint" or "effector_joint" not in controls:
                    assert ET.tostring(node).strip() == ET.tostring(common[name]).strip(), name
    for model in (robot, test):
        compiler = model.find("mujoco/compiler")
        assert compiler.get("discardvisual") == "true" and compiler.get("inertiafromgeom") == "false"
    shapes = Counter(node.tag for node in robot.findall("link/collision/geometry/*"))
    assert shapes == {"box": 8, "cylinder": 11}
    paths = meshes(robot)
    q = dict.fromkeys(MOBILE, 0.0)
    frames = fk(robot, q)
    check_wheels(robot, frames)
    arm_frames = fk(arm, q, "base_link")
    compare_frames(arm_frames, {name: frames[name] for name in arm_frames})
    parts = bodies(robot, frames)
    assert len(parts) == 16
    combined = groups(parts)
    np.testing.assert_allclose([v[0] for v in combined.values()],
                               [27.781566479, 16.051073461, 11.730493018], atol=1e-9, rtol=0)
    m, com, tensor = combined["full"]
    print("Zero, dummy_link", m, com, tensor, "yaw about origin", tensor[2, 2] + m * (com[:2] @ com[:2]))
    if args.exports:
        compare_sources(robot, paths, args.exports, args.report)
    if args.pinocchio:
        poses = [q]
        if args.report:
            poses.extend(item["angles"] for item in json.loads(args.report.read_text())["poses"])
        check_pinocchio(arm, poses)


if __name__ == "__main__":
    main()
