"""Run with python3 -B after sourcing the ROS workspace. No controller required."""

from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import xacro

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / "launch"))
from suspension import CORNERS, apply_suspension


def moments(link):
    """Mass, first moment and tensor about the common steer origin at zero travel."""
    inertial = link.find("inertial")
    mass = float(inertial.find("mass").get("value"))
    com = np.fromstring(inertial.find("origin").get("xyz"), sep=" ")
    values = inertial.find("inertia")
    tensor = np.array([[float(values.get("i" + "".join(sorted((i, j)))))
                        for j in "xyz"] for i in "xyz"])
    tensor += mass * ((com @ com) * np.eye(3) - np.outer(com, com))
    return np.r_[mass, mass * com, tensor.ravel()]


class SuspensionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        doc = xacro.process_file(str(HERE / "urdf/engibot_mujoco.urdf.xacro"))
        cls.original = doc.toxml()
        apply_suspension(doc, "rigid")
        cls.rigid = doc.toxml()
        cls.before = ET.fromstring(cls.rigid)
        apply_suspension(doc, "gas")
        cls.after = ET.fromstring(doc.toxml())

    def test_interfaces(self):
        def motors(root):
            return [j.get("name") for j in root.findall("ros2_control/joint")]

        self.assertEqual(self.original, self.rigid)
        self.assertEqual(len(motors(self.before)), 15)
        self.assertEqual(motors(self.after), motors(self.before))
        self.assertEqual(len(self.after.findall("joint[@type='prismatic']")), 4)

    def test_mass_properties(self):
        for prefix in CORNERS:
            steer = f"link[@name='{prefix}_steer']"
            carriage = f"link[@name='{prefix}_suspension']"
            np.testing.assert_allclose(
                moments(self.after.find(steer)) + moments(self.after.find(carriage)),
                moments(self.before.find(steer)), rtol=0, atol=1e-12)

    def test_travel_and_preload(self):
        spring = self.after.find("ros2_control/hardware/param[@name='suspension_spring']")
        stiffness, reference = map(float, spring.text.split())
        mass = sum(float(m.get("value")) for m in self.after.findall("link/inertial/mass"))
        for prefix in CORNERS:
            joint = self.after.find(f"joint[@name='{prefix}_suspension_joint']")
            wheel = self.after.find(f"joint[@name='{prefix}_wheel2steer_joint']")
            self.assertEqual(joint.find("parent").get("link"), prefix + "_steer")
            self.assertEqual(joint.find("child").get("link"), wheel.find("parent").get("link"))
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            self.assertAlmostEqual(np.linalg.norm(axis), 1)
            self.assertGreater(axis[2], 0)
            self.assertEqual(axis[0] < 0, prefix.startswith("front"))
            self.assertLess(reference, float(joint.find("limit").get("lower")))
            moving = sum(float(self.after.find(f"link[@name='{prefix}_{part}']/inertial/mass")
                               .get("value")) for part in ("suspension", "wheel"))
            self.assertAlmostEqual(-stiffness * reference / axis[2], (mass / 4 - moving) * 9.81,
                                   delta=0.1)


if __name__ == "__main__":
    unittest.main()
