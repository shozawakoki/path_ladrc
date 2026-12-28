import ast
import csv
from pathlib import Path
import tempfile
import unittest
from outdoor_check import Local, summary


class Survey(unittest.TestCase):
    def test_no_drive(self):
        src=Path('launch/handpush.launch.py').read_text()
        names={n.value.value for n in ast.walk(ast.parse(src))
               if isinstance(n,ast.keyword) and n.arg=='executable'}
        self.assertEqual(names,{'cxd5602pwbimu_node','imu_filter_madgwick_node',
                                'initial_yaw_corrector','gnss_odom_publisher_ttyUSB'})
        code=Path('outdoor_check.py').read_text()
        for token in ['create_publisher','create_client','socket','cmd_vel']:
            self.assertNotIn(token,code)

    def test_gga(self):
        local=Local()
        msg='HDT: $GNHDT,90,T GGA: $GNGGA,123456,3559.9994,N,13900.0000,E,4,23,0.8,0,M'
        self.assertIsNone(local.decode(msg.replace(',4,',',5,'))['east_m'])
        self.assertIsNone(local.decode(msg.replace('3559','3561'))['east_m'])
        self.assertEqual(local.decode(msg)['east_m'],0)
        self.assertAlmostEqual(local.decode(msg.replace('3559.9994','3600.0000'))['north_m'],1.11,2)

    def test_survey(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            for k in ['gga','gps','imu']:
                rows=[]
                for i in range(201):
                    x=min(10,max(0,i/10-5))
                    rows.append(dict(t=i/10,east_m=x,north_m=0,fix=4,utc=i,
                                     x=x*1.02,y=0,yaw_rad=0,stamp_ns=i+1))
                with (root/(k+'.csv')).open('w',newline='') as f:
                    w=csv.DictWriter(f,fieldnames=rows[0])
                    w.writeheader()
                    w.writerows(rows)
            s=summary(root,'straight',20,10)
            self.assertAlmostEqual(s['gps']['error_m'],.2)
            self.assertAlmostEqual(s['gga']['error_m'],0.)
            self.assertEqual(summary(root,'static',20,None)['gga']['radius_p95_m'],5.)
