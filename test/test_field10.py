import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from field_checks import phase,check
from outdoor_route import Route,Control
from outdoor_live import Outdoor
from path_ladrc.predict import WheelBridge


class Field(unittest.TestCase):
    def test_boundaries(self):
        r=Route('square',.1,.2,10)
        for k in range(4):
            start=(r.line+r.turn)*k
            self.assertEqual(phase(r,start*.005),'line'+str(k+1))
            self.assertEqual(phase(r,(start+r.line)*.005),'turn'+str(k+1))
        self.assertEqual(phase(r,r.T),'hold')

    def test_aborted(self):
        with tempfile.TemporaryDirectory() as root:
            p=Path(root)
            (p/'meta.json').write_text(json.dumps(dict(cfg=dict(shape='straight',vmax=.1,wmax=.2,side=10,trial=1))))
            (p/'summary.json').write_text(json.dumps(dict(mode='auto',reason='tracking deviation',result='ABORTED')))
            (p/'samples.csv').write_text('t,dt,ros_ns,sent,cross_m,along_m,yaw_error_rad,omega,v,limited_R_A,limited_L_A\n0,0,1000,1,0,0,0,0,0,-.1,.2\n.005,.005,5001000,0,-.01,0,.1,.2,0,8,8\n')
            (p/'gga.csv').write_text('stamp_ns,fix\n100,4\n1000,4\n5001000,5\n')
            d=check(p)
            self.assertEqual(d['result'],'ABORTED')
            self.assertEqual(d['control_Hz'],200)
            self.assertEqual(d['gga']['fix4_fraction'],.5)
            self.assertEqual(d['peaks']['sent_R_A']['value'],-.1)
            self.assertEqual(d['segments']['line1']['max_abs_cross_mm'],10)
            self.assertTrue((p/'segments.csv').is_file())

    def test_stationary_live_loop_fake_clock(self):
        d=Outdoor(None)
        d.armed=False
        d.bridge=WheelBridge([.3,.5,.03])
        d.feedback.position=(0.,0.)
        d.sensors=SimpleNamespace(cfg=dict(origin=(0,0,0),ekf_offset=(0,0)),diagnostic=(.1,4,25))
        saved=[]
        d.log=SimpleNamespace(put=lambda k,v:saved.append(v))
        def wait(deadline):
            d.now=deadline
            d.ns=round(deadline*1e9)
            d.data={k:(deadline,(0.,0.)) for k in ('velocity','current','position')}
            d.bridge.push(d.ns,(0.,0.))
        d.wait=wait
        d.sensors.snapshot=lambda:(d.ns,dict(stamp_ns=d.ns//100000000*100000000,x=0.,y=0.,yaw_rad=0.),{})
        d.now=10.
        with patch('outdoor_live.time.monotonic',lambda:d.now):
            d.follow_route(Control(Route('straight',.1,.2,.3),True),{})
        self.assertGreaterEqual(saved[-1]['t'],10.625)
        self.assertEqual(saved[-1]['segment'],'hold')
        self.assertEqual(saved[-1]['satellites'],25)
        self.assertFalse(any(v['sent'] for v in saved))
