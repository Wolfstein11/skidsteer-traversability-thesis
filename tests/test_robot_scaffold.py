"""Static tests; not Gazebo or dynamic validation."""
import ast
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

P = Path(__file__).resolve().parents[1] / "ros2_ws/src/skidsteer_description"
X = "{http://www.ros.org/wiki/xacro}"

class RobotScaffoldTests(unittest.TestCase):
    def test_xml(self):
        for p in ("package.xml", "urdf/skidsteer.urdf.xacro", "worlds/flat.sdf"):
            with self.subTest(path=p):
                ET.parse(P / p)

    def test_four_wheels(self):
        root = ET.parse(P / "urdf/skidsteer.urdf.xacro").getroot()
        actual = {x.get("id") for x in root.findall(X + "wheel_module")}
        self.assertEqual(actual, {"front_left", "front_right", "rear_left", "rear_right"})

    def test_suspension_variants(self):
        root = ET.parse(P / "urdf/skidsteer.urdf.xacro").getroot()
        self.assertIsNotNone(root.find(".//" + X + "if"))
        self.assertIsNotNone(root.find(".//" + X + "unless"))
        self.assertEqual(len(root.findall(".//gazebo/plugin/left_joint")), 2)
        self.assertEqual(len(root.findall(".//gazebo/plugin/right_joint")), 2)

    def test_launch_syntax(self):
        ast.parse((P / "launch/sim.launch.py").read_text(encoding="utf8"))
