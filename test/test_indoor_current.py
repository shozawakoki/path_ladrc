import csv
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
import indoor_current as check


class ReplayTests(unittest.TestCase):
    def test_no_drive(self):
        code=(check.BENCH/'plugins.cpp').read_text()
        launch=(check.BENCH/'bench.launch.py').read_text()
        for key in ['socket(', 'can_frame', 'cmd_vel', 'diff_drive_controller', 'zlac8015d_hardware']:
            self.assertNotIn(key,code+launch)
        for path in ['system.xml','controller.xml','package.xml.in']:
            ET.parse(check.BENCH/path)
        self.assertIn('current_command_a',launch)
        self.assertNotIn('name="velocity"',launch)
        compile(launch,'bench.launch.py','exec')

    def test_log(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            cfg=dict(shape='straight',side=1.,vmax=.2,wmax=.2,mode='shadow',
                     site='online_axle',permit=False)
            def save(name,obj):
                (root/(name+'.json')).write_text(json.dumps(obj))
            save('meta',dict(cfg=cfg))
            save('status',dict(complete=True,reason='complete'))
            save('summary',dict(axle_input_verified=True,ticks=2876))
            fields='t dt ekf_age joint_age x y theta qR qL mode ros_ns'.split()
            def write(bad):
                with (root/'samples.csv').open('w') as stream:
                    f=csv.writer(stream)
                    f.writerow(fields)
                    for i in range(2876):
                        age=.1 if bad and i==2 else i%20*.005
                        f.writerow([i*.005,.005 if i else 0,age,0,0,0,0,0,0,'shadow',i*5000000])
            write(False)
            rows=check.prepare(root,root/'trace')
            self.assertEqual(len(rows),2876)
            self.assertEqual(rows[0][:10],(0,)*10)
            self.assertEqual(max(r[8] for r in rows),.5)
            write(True)
            with self.assertRaisesRegex(ValueError,'source time reversed'):
                check.prepare(root,root/'bad')
            cfg['permit']=True
            save('meta',dict(cfg=cfg))
            with self.assertRaises(ValueError):
                check.prepare(root,root/'armed')
