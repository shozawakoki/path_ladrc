import csv
import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from outdoor_route import Control, Route, arguments, run, anchor
from outdoor_live import Outdoor, convert_ekf


class OutdoorTest(unittest.TestCase):
    def test_options(self):
        with patch('sys.stderr'):
            for opts in [['--route','circle'],['--route','straight','--arm'],
                         ['--route','straight','--shadow','--arm','--ekf-offset','0','0']]:
                with self.assertRaises(SystemExit):
                    arguments(['--trial','1']+opts)

    def test_no_tx(self):
        d=Outdoor(None)
        d.armed=False
        with self.assertRaises(RuntimeError):
            d.send(b'bad')
        c=Control(Route('straight'),True)
        c.commit((120,-500))
        self.assertEqual(c.prev,(0.,0.))

    def test_wrap(self):
        r=Route('square',.1,.2,10)
        self.assertAlmostEqual(r.T,808.92)
        c=Control(r)
        c.step(0,(0,0,2*math.pi),(0,0))
        c.commit((230,-500))
        c.step(.005,(0,0,0),(0,0))
        self.assertEqual(c.row['prev_R_A'],.23)
        self.assertAlmostEqual(c.row['yaw_error_rad'],0)
        with self.assertRaisesRegex(ValueError,'pose jump'):
            c.step(.01,(.04,0,0),(0,0))

    def test_yaw_stop(self):
        c=Control(Route('straight'))
        with self.assertRaisesRegex(RuntimeError,'tracking deviation'):
            for k in range(5):
                c.step(.005*k,(0,0,k*.04),(0,0))
        self.assertAlmostEqual(c.row['yaw_error_rad'],.16)

    def test_transform(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            (p/'ekf_map.csv').write_text('stamp_ns,x,y,yaw_rad\n1,3,4,1.5707963267948966\n2,3,5,1.5707963267948966\n')
            cfg=dict(origin=anchor((3,4,math.pi/2),(.2,.1)),ekf_offset=[.2,.1])
            convert_ekf(p,cfg)
            with (p/'ekf.csv').open() as f:
                rows=list(csv.DictReader(f))
            self.assertAlmostEqual(float(rows[0]['x']),0)
            self.assertAlmostEqual(float(rows[1]['x']),1)

    def test_abort(self):
        with tempfile.TemporaryDirectory() as d,patch('outdoor_live.live',side_effect=RuntimeError('stale')):
            with self.assertRaises(RuntimeError):
                run(arguments(['--route','square','--shadow','--trial','3','--root',d]))
            self.assertFalse(json.loads(next(Path(d).rglob('status.json')).read_text())['complete'])
            self.assertIn('stale',next(Path(d).rglob('summary.json')).read_text())

    def test_csv(self):
        with tempfile.TemporaryDirectory() as d:
            p=run(arguments(['--route','straight','--trial','3','--side','.3','--root',d]))
            for key,cols in [('joint',['stamp_ns','right','left']),('ekf',['stamp_ns','x','y']),
                             ('samples',['t','ros_ns','theta','z3y','sent'])]:
                with (p/(key+'.csv')).open() as f:
                    rows=list(csv.DictReader(f))
                self.assertTrue(set(cols)<=rows[0].keys())
            self.assertAlmostEqual(float(rows[-1]['t']),5.565)
            self.assertTrue(all(r['sent']=='0' for r in rows))
            self.assertTrue(json.loads((p/'meta.json').read_text())['cfg']['synthetic'])
