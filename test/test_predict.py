import unittest
from math import pi
from path_ladrc.predict import WheelBridge
from path_ladrc.core import R,L


class TestBridge(unittest.TestCase):
    def setUp(self):
        self.b=WheelBridge([.3,.5,.12])

    def test_two_fixes(self):
        for i in range(41):
            t=i*5000000
            self.b.push(t,(1/R,1/R))
            k=i//20
            (x,y,h),new=self.b.at(t,k*100000000,(k*.11,0,0))
            self.assertAlmostEqual(x,k*.11+i%20*.005)
            self.assertEqual(new,i%20==0)

    def test_mid_interval_delayed(self):
        self.b.push(0,(0,0))
        self.b.push(10000000,(1/R,1/R))
        p,_=self.b.at(15000000,5000000,(0,0,0))
        self.assertAlmostEqual(p[0],.00875)

    def test_rotation(self):
        q=L/(2*R)
        self.b.push(0,(q,-q))
        p,_=self.b.at(100000000,0,(0,0,pi-.05))
        self.assertAlmostEqual(p[2],-pi+.05)
        self.assertEqual(p[:2],(0,0))

    def test_bad_clock_and_gaps(self):
        self.b.push(0,(0,0))
        with self.assertRaises(ValueError):
            self.b.push(0,(0,0))
        for t,f in [(1,2),(130000000,0),(310000000,0)]:
            with self.assertRaises(ValueError):
                self.b.at(t,f,(0,0,0))
        self.b.push(150000000,(0,0))
        with self.assertRaises(ValueError):
            self.b.at(155000000,0,(0,0,0))
