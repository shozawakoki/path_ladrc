import csv
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from outdoor_check import FULL, sample, summary


class WheelSurvey(unittest.TestCase):
    def test_joint(self):
        m=NS(header=NS(stamp=NS(sec=1,nanosec=5)),
             name=['left_wheel_joint','right_wheel_joint'],
             position=[1.,3.],velocity=[-1.,1.],effort=[])
        r=sample('joint',m,None)
        self.assertEqual((r['posR'],r['posL'],r['v']),(3.,1.,0.))
        self.assertGreater(r['omega'],0)
        m.name.reverse()
        self.assertLess(sample('joint',m,None)['omega'],0)

    def test_full(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            for key in FULL:
                with (root/(key+'.csv')).open('w',newline='') as f:
                    w=csv.writer(f)
                    w.writerow('t east_m north_m x y fix utc yaw_rad stamp_ns posR posL'.split())
                    for i in range(201):
                        d=min(10,max(0,i/10-5))
                        w.writerow([i/10,d,0,d,0,4,i,0,i+1,d/.064,d/.064])
            s=summary(root,'straight',20,10,FULL)
            self.assertEqual(s['joint']['error_m'],0)
            self.assertEqual(s['ekf']['error_m'],0)
            (root/'joint.csv').unlink()
            with self.assertRaises(FileNotFoundError):
                summary(root,'straight',20,10,FULL)
