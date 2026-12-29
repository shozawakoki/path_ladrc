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

    def test_static_rebuild(self):
        import json
        from outdoor_check import epoch_stats
        from outdoor_report import rebuild
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            cfg=dict(site='outdoor',topics=FULL,mode='static',condition='static_diagnostic',
                     diagnostic_only=True,seconds=20)
            (root/'meta.json').write_text(json.dumps(dict(cfg=cfg)))
            (root/'status.json').write_text(json.dumps(dict(complete=True,log_error='')))
            for key in FULL:
                with (root/(key+'.csv')).open('w',newline='') as f:
                    w=csv.writer(f)
                    w.writerow('t east_m north_m x y fix utc yaw_rad stamp_ns posR posL'.split())
                    for i in range(201):
                        w.writerow([i/10,i%2*.001,0,0,0,4,'000000.00',0,i+1,0,0])
            live=[dict(fix=4,utc='000000.00',east_m=i%2*.001,north_m=0) for i in range(201)]
            s=rebuild(root)
            self.assertTrue(s['diagnostic_only'])
            self.assertEqual(s['gga']['fix4_fraction'],1.)
            self.assertEqual(s['gga']['distinct_fix_epochs'],1)
            for k,v in epoch_stats(live).items():
                self.assertEqual(s['gga'][k],v)
            self.assertEqual(json.loads((root/'summary.json').read_text()),s)
            with self.assertRaises(FileExistsError):
                rebuild(root)
