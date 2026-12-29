import math
import unittest
from indoor_line import Line,HEADER,H
from indoor_yaw_report import analyze
from path_ladrc.core import R,L


class YawTests(unittest.TestCase):
    def test_turn(self):
        line=Line(direct_8a=True)
        for i in range(101):
            h=.0015*i
            p=h*L/(2*R)
            line.tick(i*H,(p,-p),(.1,-.1),h,(0,0),(0,)*4,guard=False)
        rows=[dict(zip(HEADER.split(','),row)) for row in line.rows]
        result,trace=analyze(rows)
        self.assertLess(result['max_decomposition_error_A'],1e-12)
        self.assertLess(abs(result['signed_peaks']['diff_deg']['value']),1e-12)
        self.assertAlmostEqual(trace[-1]['imu_deg'],math.degrees(.15))
        self.assertAlmostEqual(result['first_abs_yaw_s']['8'],.47)
        with self.assertRaises(ValueError): analyze(rows[:1]+rows[8:])
