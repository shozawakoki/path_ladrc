import unittest
from types import SimpleNamespace
from math import pi
import yaml
from path_ladrc.core import *
from path_ladrc.session import Trial
from simulate import MemoryDrive


class Tests(unittest.TestCase):
    def setUp(self):
        with open('config/trial.yaml') as f:
            self.c=yaml.safe_load(f)
        self.c.update(mode='auto',permit=True,trip_a=1.)
        self.drive=MemoryDrive()
        self.r=Route('straight')
        self.t=Trial(self.r,self.c,self.drive)

    def step(self,t=0.,p=(0,0,0),q=(0,0),age=(0,0,0),meas=(0,0)):
        return self.t.step(t,p,q,age,meas)

    def test_reference(self):
        for k,d in zip(['straight','square','circle'],[18.75,86.8,58.905]):
            r=Route(k)
            self.assertAlmostEqual(r.T,d)
            self.assertEqual(r.at(d),r.at(d+5))
            self.assertAlmostEqual(r.at(d).theta_ref,0 if k=='straight' else TAU)
            low=Route(k,.2,.3)
            self.assertGreater(low.T,d)
            for i in range(1001):
                a=low.at(low.T*i/1000)
                self.assertLessEqual(abs(a.v_ref),.200001)
                self.assertLessEqual(abs(a.omega_ref),.300001)
        turn=Route('square').at(18.75+1.475)
        self.assertEqual(turn.v_ref,0)
        self.assertGreater(turn.omega_ref,0)

    def test_geometry(self):
        p=local((1.8,4,pi/2),(2,3,pi/2),(0,.2))
        for a,b in zip(p,[1,0,0]):
            self.assertAlmostEqual(a,b)
        self.assertEqual(velocity(1,1),(.064,0))
        self.assertGreater(velocity(1,-1)[1],0)
        msg=SimpleNamespace(name=['L','aux','R'],velocity=[-1,10,2])
        self.assertEqual(wheels(msg,['R','L'],[1,-1]),(2,1))
        with self.assertRaises(ValueError):
            wheels(msg,['R','R'],[1,1])

    def test_wrap(self):
        o=Observer((0,0,pi-.001))
        z=o.advance((0,0,-pi+.001),(0,0),H)
        self.assertLess(abs(z[0]+A),1e-5)

    def test_interval(self):
        self.step()
        a=self.step(H,(.01,0,0))
        self.assertAlmostEqual(abs(a['appliedR']),.01)
        b=self.step(2*H,(.01,0,0),meas=(.3,.3))
        self.assertEqual(b['prevR'],a['appliedR'])
        self.assertNotEqual(b['measR'],b['prevR'])
        self.assertEqual(limit((100,-100),(0,0),.5,200,H),(.5,-.5))

    def test_gate(self):
        for mode in ('manual','shadow'):
            with self.assertRaises(ValueError):
                Trial(self.r,dict(self.c,mode=mode),self.drive)
        with self.assertRaises(PermissionError):
            Trial(self.r,dict(self.c,permit=False),self.drive)
        with self.assertRaises(ValueError):
            Trial(self.r,self.c)
        with self.assertRaises(ValueError):
            Trial(self.r,dict(self.c,cap=9),self.drive)

    def test_faults(self):
        for kwargs in [dict(t=.05),dict(t=0),dict(p=(1,0,0)),dict(age=(1,0,0)),
                       dict(q=(40,0)),dict(meas=(1.1,0)),dict(p=(math.nan,0,0))]:
            self.setUp()
            self.step()
            with self.assertRaises(ValueError):
                self.step(**dict({'t':H},**kwargs))
            self.assertTrue(self.drive.stopped)
            with self.assertRaises(RuntimeError):
                self.step()
        self.setUp()
        self.drive.stopped=True
        with self.assertRaises(ValueError):
            self.step()

    def test_end(self):
        self.step()
        for i in range(1,self.r.steps+1001):
            self.step(i*H)
        self.assertTrue(self.drive.stopped)
        self.assertEqual(self.t.reason,'complete')


import math
