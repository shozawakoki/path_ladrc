import unittest
from types import SimpleNamespace as NS
from compare_ekf import EVENT,event_class,metrics


class Mock:
    def __init__(self):
        self.timer=NS(cancel=lambda:setattr(self,'cancelled',True))
        self.fused_pub=NS(topic_name=EVENT)
        self.ekf_publish_TF=False
        self.GpsXY=None
        self.n=0

    def sensor_a_callback(self,data):
        self.input=data

    def publish_fused_value(self):
        self.n+=1


class Compare(unittest.TestCase):
    def test_delivery(self):
        node=event_class(Mock)()
        self.assertTrue(node.cancelled)
        m=NS(header=NS(stamp=NS(sec=1,nanosec=0)))
        node.sensor_a_callback(m)
        self.assertEqual(node.n,0)
        node.GpsXY=[0,0]
        m.header.stamp.sec+=1
        node.sensor_a_callback(m)
        self.assertEqual(node.n,1)
        with self.assertRaises(ValueError):
            node.sensor_a_callback(m)

    def test_gaps(self):
        result=metrics([(0,0),(100000000,100000000),(300000000,300000000)])
        self.assertEqual(result['stamp_over150'],1)
