from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


URDF = Path(__file__).resolve().parents[1] / "roboarm.urdf"


class RoboarmUrdfTest(unittest.TestCase):
    def setUp(self):
        self.root = ET.parse(URDF).getroot()
        self.links = {link.attrib["name"]: link for link in self.root.findall("link")}
        self.joints = {joint.attrib["name"]: joint for joint in self.root.findall("joint")}

    def test_root_is_massless_dummy_with_fixed_child(self):
        child_links = {
            joint.find("child").attrib["link"] for joint in self.joints.values()
        }
        roots = [name for name in self.links if name not in child_links]
        self.assertEqual(roots, ["base_link_dummy"])
        self.assertIsNone(self.links["base_link_dummy"].find("inertial"))

        joint = self.joints["base_link_dummy_joint"]
        self.assertEqual(joint.attrib["type"], "fixed")
        self.assertEqual(joint.find("parent").attrib["link"], "base_link_dummy")
        self.assertEqual(joint.find("child").attrib["link"], "base_link")

    def test_original_root_keeps_its_inertia(self):
        inertia = self.links["base_link"].find("inertial")
        self.assertIsNotNone(inertia)
        self.assertIsNotNone(inertia.find("mass"))
        self.assertIsNotNone(inertia.find("inertia"))


if __name__ == "__main__":
    unittest.main()
