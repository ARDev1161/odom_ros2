import math
import unittest
from evaluator import evaluate

def pose(t,x=0,z=0,valid=True,q=None):
    return dict(stamp_ns=t,xyz=[x,0,z],quat_xyzw=q or [0,0,0,1],valid=valid)

class EvaluationTests(unittest.TestCase):
    def test_exact(self):
        rows=[pose(i*100_000_000,x=i) for i in range(5)]
        result=evaluate(rows,rows)
        self.assertEqual(result["ate_rmse_m"],0)
        self.assertEqual(result["valid_fraction"],1)
    def test_missing_and_invalid(self):
        truth=[pose(i*100_000_000,x=i) for i in range(5)]
        result=evaluate(truth,[pose(0),pose(200_000_000,valid=False)],max_estimate_age_ns=50_000_000)
        self.assertAlmostEqual(result["valid_fraction"],.2)
        self.assertAlmostEqual(result["invalid_fraction"],.2)
        self.assertAlmostEqual(result["missing_fraction"],.6)
    def test_interp_and_3d(self):
        truth=[pose(0),pose(100_000_000,x=2)]
        est=[pose(50_000_000,x=1,z=2)]
        self.assertEqual(evaluate(truth,est)["ate_rmse_m"],0)
        self.assertEqual(evaluate(truth,est,space="se3")["ate_rmse_m"],2)
    def test_no_truth_extrapolation(self):
        result=evaluate([pose(0),pose(100_000_000)],[pose(200_000_000)])
        self.assertIsNone(result["ate_rmse_m"])
        self.assertEqual(result["valid_samples_without_truth"],1)
    def test_no_posthoc_alignment(self):
        result=evaluate([pose(0),pose(10)],[pose(0,x=3),pose(10,x=3)])
        self.assertEqual(result["ate_rmse_m"],3)
    def test_reject_duplicate_stamp(self):
        with self.assertRaises(ValueError):
            evaluate([pose(0),pose(10)],[pose(0),pose(0)])
    def test_quaternion_sign(self):
        result=evaluate([pose(0)],[pose(0,q=[0,0,0,-1])],space="se3")
        self.assertEqual(result["orientation_rmse_rad"],0)
if __name__=="__main__":unittest.main()
