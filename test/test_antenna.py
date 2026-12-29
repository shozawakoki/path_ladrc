import math
import unittest
import tempfile
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

from antenna import axle_message, audit, AXLE_GPS
from courtyard_ekf import build
from outdoor_live import check_geometry,convert_ekf
from outdoor_route import arguments


def antenna(h):
    p=NS(x=2-.215*math.sin(h),y=3+.215*math.cos(h))
    q=NS(x=0.,y=0.,z=math.sin(h/2),w=math.cos(h/2))
    return NS(header=NS(stamp=0),pose=NS(pose=NS(position=p,orientation=q)))


class Correction(unittest.TestCase):
    def test_rotation(self):
        for i in range(-360,361):
            m=antenna(math.radians(i))
            out=axle_message(m)
            self.assertAlmostEqual(out.pose.pose.position.x,2)
            self.assertAlmostEqual(out.pose.pose.position.y,3)
            self.assertAlmostEqual(math.hypot(m.pose.pose.position.x-2,m.pose.pose.position.y-3),.215)

    def test_invalid(self):
        with self.assertRaises(ValueError): axle_message(antenna(math.nan))
        with self.assertRaises(ValueError): check_geometry({})
        check_geometry(dict(position_point='axle',gnss_offset_m=[0,.215],gnss_topic=AXLE_GPS))
        with patch('sys.stderr'),self.assertRaises(SystemExit):
            arguments('--route straight --trial 1 --arm --ekf-offset 0 .215'.split())
        self.assertTrue(arguments('--route square --trial 1 --arm --ekf-offset 0 0'.split()).arm)

    def test_pair(self):
        class Filter:
            def __init__(self): self.sub_b=object()
            def destroy_subscription(self,_): return True
            def sensor_b_callback(self,m): self.msg=m
        class GPS:
            def __init__(self): self.odom_msg=antenna(math.pi/2)
            def get_gps_data(self,m): self.odom_msg.header.stamp=42
            def create_publisher(self,typ,topic,depth):
                self.topic=topic
                return NS(publish=lambda m:setattr(self,'msg',m))
        E,G=build(Filter,GPS,publish_axle=True)
        e=E()
        g=G(e)
        g.get_gps_data(NS(data='HDT:$GNHDT,30,T,GGA:$GNGGA,115959.90,3500.0,N,13900.0,E,4,24,0.7,3,M'))
        self.assertIs(e.msg,g.msg)
        self.assertEqual(g.topic,AXLE_GPS)
        self.assertEqual(e.msg.header.stamp,42)
        self.assertAlmostEqual(e.msg.pose.pose.position.x,2)
        self.assertAlmostEqual(g.odom_msg.pose.pose.position.x,1.785)

    def test_files(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            for key,y in [('gps_antenna',3.215),('gps_axle',3),('ekf',3)]:
                (p/(key+'_map.csv')).write_text(f'stamp_ns,x,y,yaw_rad\n1,2,{y},0\n')
            convert_ekf(p,dict(origin=(2,3,0),ekf_offset=(0,0),correction='before_fusion'))
            self.assertEqual((p/'gps.csv').read_text(),(p/'ekf.csv').read_text())
            a=audit(p)
            self.assertEqual(a['matched'],1)
            self.assertAlmostEqual(a['min_m'],.215)
            self.assertAlmostEqual(a['max_projection_error_m'],0)
