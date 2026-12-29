import csv
import json
from pathlib import Path
import tempfile
import unittest
from wheel_current_report import report


class WheelReportTest(unittest.TestCase):
    def test_signed_motion_and_wrap(self):
        with tempfile.TemporaryDirectory() as d:
            d=Path(d)
            (d/'summary.json').write_text(json.dumps(dict(result='PULSE_COMPLETE',args=dict(wheel='left',direction='positive'))))
            with (d/'samples.csv').open('w') as f:
                w=csv.writer(f)
                w.writerow('t_s,dt_s,sent_R_A,sent_L_A,meas_R_A,meas_L_A,qR_rad_s,qL_rad_s,pos_R_rad,pos_L_rad'.split(','))
                w.writerows([[.005,.005,0,.1,0,.1,0,.2,0,0],[.01,.005,0,.1,0,.1,0,.2,0,.01]])
            with (d/'frames.csv').open('w') as f:
                w=csv.writer(f)
                w.writerow(['rx_elapsed_s','kind','R','L'])
                w.writerows([[.001,'position',0,-2147483647],[.002,'position',0,2147483645]])
            r=report(d)
            self.assertEqual(r['wheels']['L']['full_capture_net_counts'],4)
            self.assertEqual(r['wheels']['L']['classification'],'signed_feedback_consistent')
            self.assertEqual(r['wheels']['R']['classification'],'uncommanded_stationary')
            self.assertFalse(r['physical_direction_verified'])
            self.assertAlmostEqual(r['rate_Hz'],200)
