import unittest
from types import SimpleNamespace as NS
from courtyard_ekf import FixGate,build


def fix(t='115959.90',q=4):
    return f'HDT:$GNHDT,30,T,GGA:$GNGGA,{t},3500.0,N,13900.0,E,{q},24,0.7,3,M'


class Base:
    def __init__(self):
        self.sub_b=object()
        self.GpsXY=None
        self.is_initialized=True
    def destroy_subscription(self,s):
        return s is self.sub_b
    def determination_of_R(self):
        if self.GpsXY is not None:
            self.gps_rr_flag=0
        return self.gps_rr_flag
    def sensor_b_callback(self,m):
        self.GpsXY=[75.85,19.95]
    def KalfGPSXY(self):
        return self.GpsXY
    def KalfXY(self):
        return 0


class GPS:
    def __init__(self):
        self.odom_msg=NS(header=NS(stamp=0))
    def get_gps_data(self,m):
        self.odom_msg.header.stamp+=1


class Courtyard(unittest.TestCase):
    def test_in_zone(self):
        E,G=build(Base,GPS)
        e=E()
        g=G(e)
        g.get_gps_data(NS(data=fix()))
        self.assertEqual(e.determination_of_R(),1)
        self.assertEqual(e.KalfGPSXY(),[75.85,19.95])
        self.assertEqual(e.determination_of_R(),0)
        e.KalfXY()
        self.assertEqual(e.counts['gps_update'],1)
        self.assertEqual(e.counts['prediction_only'],1)

    def test_fresh(self):
        g=FixGate()
        self.assertTrue(g.accept(fix('235959.90'),0))
        self.assertEqual(g.consume(.31),'stale')
        self.assertTrue(g.accept(fix('000000.00'),1))
        self.assertFalse(g.accept(fix('000000.00'),1.1))
        self.assertFalse(g.accept(fix('235959.90'),1.2))
        self.assertFalse(g.accept(fix('000000.10',5),1.3))
        self.assertFalse(g.accept('bad',1.4))
        self.assertFalse(g.accept(fix('000000.20').replace('3500.0','nan'),1.5))
