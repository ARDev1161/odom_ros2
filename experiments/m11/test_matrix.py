import json
import unittest
from pathlib import Path
from matrix import build_plan, masks

class MatrixTests(unittest.TestCase):
    def setUp(self):
        self.manifest=json.loads(Path(__file__).with_name("manifest.json").read_text())
    def test_full_matrix(self):
        p=build_plan(self.manifest,5,mode="exhaustive")
        self.assertEqual(len(p["recordings"]),80)
        self.assertEqual(len({(r["robot"],r["world"]) for r in p["recordings"]}),16)
        self.assertEqual(len({r["dataset_id"] for r in p["recordings"]}),80)
        self.assertEqual(len({e["evaluation_id"] for e in p["evaluations"]}),len(p["evaluations"]))
        self.assertEqual(p,build_plan(self.manifest,5,mode="exhaustive"))
    def test_ablation(self):
        self.assertEqual(len(masks(["a","b","c","d"],"exhaustive")),16)
        m=masks(["a","b","c","d"],"smoke")
        for s in ["a","b","c","d"]:
            self.assertIn([s],m)
            self.assertIn(sorted(set("abcd")-{s}),m)
        self.assertIn([],m)
    def test_shared_physical_source(self):
        self.manifest["robots"]["turtlebot3"]["sources"]["vio"]=["imu","rgb"]
        p=build_plan(self.manifest,1,mode="exhaustive")
        ids={r["dataset_id"] for r in p["recordings"] if r["robot"]=="turtlebot3"}
        for e in p["evaluations"]:
            if e["dataset_id"] in ids and "imu" not in e["physical_enabled"]:
                self.assertNotIn("vio",e["enabled"])
    def test_planned_not_available(self):
        p=build_plan(self.manifest,1)
        self.assertFalse(any("vision" in e["enabled"] for e in p["evaluations"]))
    def test_bad_parameters(self):
        with self.assertRaises(ValueError): build_plan(self.manifest,0)
        with self.assertRaises(ValueError): build_plan(self.manifest,1,"unknown")
if __name__=="__main__": unittest.main()
