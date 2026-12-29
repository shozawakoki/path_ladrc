import math
import unittest
from wheel_odom import Axle,R,L


class TestAxle(unittest.TestCase):
    def test_motion(self):
        a=Axle()
        a.update(1,0.,0.)
        self.assertAlmostEqual(a.update(10000001,.1,.1)[0],.1*R)
        x,y,h,v,w=a.update(20000001,.2,0.)
        self.assertEqual(y,0.)
        self.assertAlmostEqual(h,.2*R/L)
        self.assertGreater(w,0.)
        self.assertEqual(v,0.)

    def test_arc(self):
        a=Axle()
        a.update(1,0.,0.)
        x,y,h,v,w=a.update(50000001,1.,0.)
        self.assertAlmostEqual(x,L/2*math.sin(h))
        self.assertAlmostEqual(y,L/2*(1-math.cos(h)))

    def test_reject(self):
        for ns,q in [(0,0),(1,0),(200000000,0),(5000001,100),(5000001,math.nan)]:
            a=Axle()
            a.update(1,0.,0.)
            with self.assertRaises(ValueError):
                a.update(ns,q,q)
