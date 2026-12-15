"""Inspect launch actions, R2 assets and SDK parsing without building or starting nodes."""

from copy import deepcopy
import ctypes
from importlib.util import module_from_spec, spec_from_file_location
from itertools import product
from math import isclose, pi
import os
from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, LogInfo, Shutdown


PACKAGE = Path(__file__).resolve().parents[1]
DESCRIPTION = PACKAGE.parents[1] / "Description" / "engibot_description"
SDK = Path(os.environ.get("ENGIBOT_MUJOCO_ROOT", Path.home() / "myk/mujoco/mujoco-4.1.0"))


def part_sizes(faces):
    assert faces > 0
    count = (faces + 199999) // 200000
    size, extra = divmod(faces, count)
    return [size + (index < extra) for index in range(count)]


def check_stl_decoder(library, file):
    # Exercise the SDK's STL decoder without compiling a model. In 4.1.0
    # mjVFS contains one opaque pointer (mjmodel.h).
    ptr = ctypes.c_void_p
    string = ctypes.c_char_p
    integer = ctypes.c_int
    library.mj_defaultVFS.argtypes = [ptr]
    library.mj_defaultVFS.restype = None
    library.mj_deleteVFS.argtypes = [ptr]
    library.mj_deleteVFS.restype = None
    library.mj_addBufferVFS.argtypes = [ptr, string, ptr, integer]
    library.mj_addBufferVFS.restype = integer
    library.mju_openResource.argtypes = [string, string, ptr, string, ctypes.c_size_t]
    library.mju_openResource.restype = ptr
    library.mju_readResource.argtypes = [ptr, ctypes.POINTER(ptr)]
    library.mju_readResource.restype = integer
    library.mju_closeResource.argtypes = [ptr]
    library.mju_closeResource.restype = None
    library.mju_decodeResource.argtypes = [ptr, string, ptr, string, integer]
    library.mju_decodeResource.restype = ptr
    data = file.read_bytes()
    sizes = part_sizes(int.from_bytes(data[80:84], "little"))
    assert sizes == [194198, 194198]
    vfs = ctypes.byref(ptr())
    library.mj_defaultVFS(vfs)
    error = ctypes.create_string_buffer(1024)
    names = []
    try:
        offset = 84
        for index, size in enumerate(sizes):
            name = f"{file.stem}__part_{index}.stl"
            records = data[offset:offset + 50 * size]
            block = data[:80] + size.to_bytes(4, "little") + records
            assert library.mj_addBufferVFS(vfs, name.encode(), block, len(block)) == 0
            names.append(name)
            offset += len(records)
        assert offset == len(data)
        offset = 84
        for name, size in zip(names, sizes):
            resource = library.mju_openResource(None, name.encode(), vfs, error, len(error))
            assert resource, error.value.decode()
            try:
                raw = ptr()
                assert library.mju_readResource(resource, ctypes.byref(raw)) == 84 + 50 * size
                assert ctypes.string_at(raw.value + 84, 50 * size) == data[offset:offset + 50 * size]
                offset += 50 * size
                spec = library.mju_decodeResource(resource, b"", vfs, error, len(error))
                assert spec, error.value.decode()
                library.mj_deleteSpec(spec)
            finally:
                library.mju_closeResource(resource)
    finally:
        library.mj_deleteVFS(vfs)
    return names


def check_spec(xml, mobile):
    # MuJoCo 4.1.0 mjtObj values from mjtype.h. Only use opaque pointers.
    library = ctypes.CDLL(str(SDK / "lib/libmujoco.so.4.1.0"))
    assert library.mj_version() == 4001000
    ptr = ctypes.c_void_p
    library.mj_parseXMLString.restype = ptr
    library.mj_parseXMLString.argtypes = [ctypes.c_char_p, ptr, ctypes.c_char_p, ctypes.c_int]
    library.mjs_firstElement.restype = ptr
    library.mjs_firstElement.argtypes = [ptr, ctypes.c_int]
    library.mjs_nextElement.restype = ptr
    library.mjs_nextElement.argtypes = [ptr, ptr]
    library.mj_deleteSpec.argtypes = [ptr]
    library.mj_deleteSpec.restype = None

    def count(spec, kind):
        element = library.mjs_firstElement(spec, kind)
        total = 0
        while element:
            total += 1
            element = library.mjs_nextElement(spec, element)
        return total

    robot = ET.fromstring(xml)
    compiler = robot.find("mujoco/compiler")
    assert compiler.get("discardvisual") == "true"
    assert compiler.get("inertiafromgeom") == "false"
    assert robot.find("mujoco/option").get("timestep") == "0.001"
    visuals = robot.findall("link/visual/geometry/mesh")
    paths = set()
    oversized = set()
    for visual in visuals:
        uri = visual.get("filename")
        assert uri.startswith("package://engibot_description/meshes/0920_r2/")
        file = DESCRIPTION / uri.removeprefix("package://engibot_description/")
        with file.open("rb") as stream:
            stream.seek(80)
            faces = int.from_bytes(stream.read(4), "little")
        assert faces > 0 and file.stat().st_size == 84 + 50 * faces, file
        assert list(map(float, visual.get("scale", "1 1 1").split())) == [1, 1, 1]
        paths.add(file)
        if faces > 200000:
            oversized.add(file)
    assert len(paths) == (10 if mobile else 7)
    assert {file.name for file in oversized} == ({"dummy_link.stl"} if mobile else set())
    assert len(visuals) == (16 if mobile else 7)
    if mobile:
        for side, part in product(("left", "right"), ("steer", "wheel")):
            origin = robot.find(f"link[@name='rear_{side}_{part}']/visual/origin")
            assert isclose(float(origin.get("rpy").split()[2]), pi)
        mass = sum(float(item.get("value")) for item in robot.findall("link/inertial/mass"))
        assert isclose(mass, 27.781566479)
    assert len(robot.findall("link/collision/geometry/cylinder")) == (11 if mobile else 3)
    assert len(robot.findall("link/collision/geometry/box")) == (8 if mobile else 6)

    for viewer in (False, True):
        if viewer:
            compiler.set("discardvisual", "false")
            compiler.set("strippath", "false")
            if mobile:
                names = check_stl_decoder(library, next(iter(oversized)))
                link = robot.find("link[@name='dummy_link']")
                visual = link.find("visual")
                link.remove(visual)
                for name in names:
                    part = deepcopy(visual)
                    part.find("geometry/mesh").set("filename", name)
                    link.append(part)
        error = ctypes.create_string_buffer(1024)
        spec = library.mj_parseXMLString(ET.tostring(robot), None, error, len(error))
        assert spec, error.value.decode()
        try:
            # Counts before adding the ground and free joint.
            assert count(spec, 3) == (15 if mobile else 6)
            instances = (17 if mobile else 7) if viewer else 0
            assert count(spec, 5) == (19 if mobile else 9) + instances
            assert count(spec, 10) == ((11 if mobile else 7) if viewer else 0)
        finally:
            library.mj_deleteSpec(spec)


def check_launch():
    spec = spec_from_file_location("simulation", PACKAGE / "launch/simulation.launch.py")
    launch = module_from_spec(spec)
    spec.loader.exec_module(launch)
    defaults = {arg.name: arg.default_value[0].perform(LaunchContext())
                for arg in launch.generate_launch_description().entities
                if isinstance(arg, DeclareLaunchArgument)}
    assert defaults == {"model": "robot", "controllers": "true", "viewer": "false"}
    topics = set()

    def share(name):
        return str(DESCRIPTION if name == "engibot_description" else PACKAGE)

    # Only evaluate launch parameters. Do not execute Node actions or require
    # an installed workspace, running ROS graph, GLFW or a display.
    with patch.object(launch, "Node", side_effect=lambda **kwargs: kwargs), \
            patch.object(launch, "get_package_share_directory", share), \
            patch("ament_index_python.packages.get_package_share_directory", share), \
            patch.object(launch, "get_package_prefix", return_value=str(PACKAGE)):
        for mobile, controllers, viewer in product((False, True), repeat=3):
            context = LaunchContext()
            context.launch_configurations.update(
                model="robot" if mobile else "arm", controllers=str(controllers).lower(),
                viewer=str(viewer).lower())
            with patch.object(launch, "viewer_unavailable", return_value=None):
                actions = launch.start_simulation(context)
            control, spawner = actions[:2]
            assert control["executable"] == "ros2_control_node"
            assert spawner["executable"] == "spawner"
            params = control["parameters"][0]
            assert params["update_rate"] == 1000 and not params["use_sim_time"]
            plugins = [key for key in params if key.endswith(".type")]
            expected = ["joint_state_broadcaster.type"]
            if controllers:
                expected.extend(["arm_mit_controller.type", "arm_motion_controller.type"])
                if mobile:
                    expected.extend(["swerve_mit_controller.type", "swerve_mpc_controller.type"])
            assert plugins == expected
            xml = params["robot_description"].evaluate(context)
            topic = ET.fromstring(xml).find("ros2_control/hardware/param[@name='viewer_topic']")
            assert len(actions) == (3 if viewer else 2)
            if viewer:
                assert isinstance(control["on_exit"][0], Shutdown)
                assert actions[2]["executable"] == "mujoco_viewer" and "on_exit" not in actions[2]
                assert actions[2]["parameters"][0]["robot_description"].evaluate(context) == xml
                assert topic.text not in topics
                topics.add(topic.text)
                if controllers:
                    check_spec(xml, mobile)
            else:
                assert topic is None
        for available in (False, True):
            with patch.object(launch.os, "access", return_value=available), \
                    patch.dict(os.environ, {"DISPLAY": "" if available else ":0"}):
                actions = launch.start_simulation(context)
                assert len(actions) == 3 and isinstance(actions[0], LogInfo)
                xml = actions[1]["parameters"][0]["robot_description"].evaluate(context)
                assert "viewer_topic" not in xml


if __name__ == "__main__":
    assert part_sizes(1) == [1]
    assert part_sizes(200000) == [200000]
    assert part_sizes(200001) == [100001, 100000]
    assert part_sizes(400000) == [200000, 200000]
    assert part_sizes(400001) == [133334, 133334, 133333]
    check_launch()
    sources = {file.name: file.read_text() for file in (PACKAGE / "src").glob("*.?pp")}
    assert [name for name, text in sources.items() if "mj_step(" in text] == ["mujoco_system.cpp"]
    assert sources["mujoco_system.cpp"].count("mj_step(") == 1
    assert "mj_fwdPosition(" in sources["snapshot.hpp"]
    print("PASS: 8 launch combinations, headless fallback, R2 STL decoding (2 x 194198), URDF specs, one step site")
