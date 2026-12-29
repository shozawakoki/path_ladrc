import unittest
from wheel_odom import state


class WheelStatus(unittest.TestCase):
    def test_stream(self):
        self.assertEqual(state(0,None,0),'NO_JOINT_PUBLISHER')
        self.assertEqual(state(2,.01,0),'DUPLICATE_JOINT_PUBLISHERS')
        self.assertEqual(state(1,None,0),'WAITING_FOR_JOINT_DATA')
        self.assertEqual(state(1,.2,12),'STALE_JOINT_DATA')
        self.assertEqual(state(1,.005,0),'WAITING_FOR_ODOM')
        self.assertEqual(state(1,.005,99),'PUBLISHING')
