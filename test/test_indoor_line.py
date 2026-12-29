import math
import unittest
from unittest.mock import patch
from indoor_line import Line,simulate,HEADER,ROUTE,END,Drive
from can_observe import FRAME
import struct

class IndoorLineTests(unittest.TestCase):
    def test_nominal(self):
        l=Line()
        simulate(l)
        self.assertEqual(ROUTE.T,5.625)
        self.assertEqual(l.rows[-1][0],END)
        self.assertLess(abs(l.x-.30),.001)
        self.assertEqual(l.y,0.)
        self.assertEqual(len(l.rows[0]),len(HEADER.split(',')))
        for a,b in zip(l.rows,l.rows[1:]):
            self.assertEqual(a[-8:-6],b[-12:-10])
            self.assertLessEqual(max(map(abs,b[-8:-6])),.5)

    def test_wrap_gap(self):
        l=Line()
        l.tick(0,(0,0),(0,0),math.pi-.001)
        l.tick(.005,(.01,.01),(0,0),-math.pi+.001)
        self.assertAlmostEqual(l.h,.002)
        with self.assertRaises(ValueError): l.tick(.04,(.01,.01),(0,0),0)

    def test_stationary_abort(self):
        l=Line()
        with self.assertRaises(RuntimeError):
            for k in range(2000): l.tick(k*.005,(0,0),(0,0),0)
        self.assertLess(l.last,ROUTE.T)

    def test_x0(self):
        d=Drive(None)
        d.pending=((0x2003,0),1.)
        raw=FRAME.pack(0x581,8,struct.pack('<BHBI',0x4b,0x2003,0,1))
        with patch('wheel_current_trial.Trial.recv',return_value=raw),patch('time.monotonic',return_value=1.001):
            with self.assertRaisesRegex(RuntimeError,'X0 active'): d.recv(1.01)

    def test_no_tx_shadow(self):
        d=Drive(None)
        clock=[1.]
        def wait(t):
            clock[0]=t
            d.data={k:(t,(0.,0.)) for k in ('position','velocity','current')}
        d.wait=wait
        wait(1.)
        class Sensor:
            def get(self): return 0.,0.
        with patch('time.monotonic',side_effect=lambda:clock[0]):
            l=Line()
            d.follow(l,Sensor(),False)
        self.assertEqual(d.tx,[])
        self.assertGreater(len(l.rows),2100)

    def test_mock_armed_stationary_stops(self):
        from can_config_read import status_words
        d=Drive(None)
        clock=[1.]
        def wait(t):
            clock[0]=t
            d.data={k:(t,(0.,0.)) for k in ('position','velocity','current')}
            d.pending=None
        wait(1.)
        d.wait=wait
        d.send=lambda raw:d.tx.append(raw)
        d.control=lambda *args,**kw:None
        d.read=lambda key,**kw:dict(value=0,words=status_words(0x15271527))
        class Sensor:
            def get(self): return 0.,0.
        with patch('time.monotonic',side_effect=lambda:clock[0]):
            with self.assertRaisesRegex(RuntimeError,'sustained saturation'):
                d.follow(Line(),Sensor(),True)
            d.stop()
        self.assertTrue(d.stop_report['zero_sent'])
        self.assertFalse(d.owned)
