import unittest
import xml.etree.ElementTree as ET
from worlds import build,NAMES
class WorldTests(unittest.TestCase):
    def test_all_worlds(self):
        for name in NAMES:
            root=ET.fromstring(build(name))
            w=root.find("world")
            self.assertEqual(w.attrib["name"],name)
            names=[m.attrib["name"] for m in w.findall("model")]
            self.assertEqual(len(set(names)),len(names))
            self.assertIn("floor",names)
            self.assertEqual(len(w.findall("plugin")),6)
            self.assertEqual(build(name),build(name))
    def test_outdoor_features(self):
        root=ET.fromstring(build("outdoor_course"))
        self.assertIsNotNone(root.find(".//model[@name='ramp']"))
        self.assertEqual(root.find(".//model[@name='low_friction_patch']//mu").text,"0.1")
if __name__=="__main__":unittest.main()
