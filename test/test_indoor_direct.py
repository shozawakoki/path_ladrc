import math
import struct
import unittest
from unittest.mock import patch
from indoor_line import Line, H, simulate
from can_observe import FRAME
from wheel_current_trial import current_packet


class DirectCurrentTests(unittest.TestCase):
    def test_step_and_wire(self):
        l=Line(direct_8a=True)
        self.assertIsNone(l.slew)
        l.codes=(-8000,8000)
        self.assertEqual(l.quantize((10,-9),.005),(8000,-8000))
        self.assertEqual(l.quantize((.6543,-2.7182),.001),(654,-2718))
        ident,n,data=FRAME.unpack(l.packet((8000,3500)))
        self.assertEqual((ident,n,struct.unpack('<hh',data[:4])),(0x201,4,(-3500,8000)))
        with self.assertRaises(ValueError): l.packet((-8001,0))
        with self.assertRaises(ValueError): l.quantize((math.nan,0),H)
        with self.assertRaises(ValueError): current_packet((501,0))
        self.assertEqual(Line().quantize((1,-1),H),(10,-10))

    def test_eso_and_cap(self):
        l=Line(direct_8a=True)
        with patch('indoor_line.command',return_value=(9.,-5.456)):
            l.tick(0,(0,0),(0,0),0)
            l.tick(H,(0,0),(0,0),0)
            self.assertEqual(l.rows[-1][-12:-10],(8.,-5.456))
            with self.assertRaisesRegex(RuntimeError,'sustained saturation'):
                for i in range(2,55): l.tick(i*H,(0,0),(0,0),0)

    def test_no_motion(self):
        l=Line(direct_8a=True)
        with self.assertRaisesRegex(RuntimeError,'tracking deviation'):
            for i in range(500): l.tick(i*H,(0,0),(0,0),0)
        self.assertAlmostEqual(l.last,1.84)
        self.assertGreater(max(r[-8] for r in l.rows),4.)

    def test_model(self):
        l=Line(direct_8a=True)
        simulate(l)
        self.assertLess(abs(l.x-.30),.001)
