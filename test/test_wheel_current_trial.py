import math
import struct
import unittest
from unittest.mock import Mock
from wheel_current_trial import (FRAME, MAX_A, READ_KEYS, OBJECTS, Trial, validate,
                                 current_packet, control_packet, profile, slew_codes,
                                 check_configuration)
from can_config_read import status_words


class WheelCurrentTest(unittest.TestCase):
    def test_plan(self):
        for route,expected in [('right',(0.2,0)),('left',(0,0.2)),
                               ('both',(.2,.2)),('spin',(.2,-.2))]:
            self.assertEqual(profile(.2,.2,.5,route,1),expected)
            self.assertEqual(profile(.2,.2,.5,route,-1),tuple(-x for x in expected))
            self.assertEqual(profile(0,.2,.5,route,1),(0,0))
            self.assertEqual(profile(1,.2,.5,route,1),(0,0))
        for args in [(math.nan,.5),(.51,.5),(.2,1),(.2,math.inf),(-.2,.5)]:
            with self.assertRaises(ValueError): validate(*args)

    def test_codes(self):
        self.assertEqual(current_packet((200,0)),FRAME.pack(0x201,4,struct.pack('<hh',0,200)))
        self.assertEqual(current_packet((0,200)),FRAME.pack(0x201,4,struct.pack('<hh',-200,0)))
        self.assertEqual(current_packet((-200,200)),FRAME.pack(0x201,4,struct.pack('<hh',-200,-200)))
        with self.assertRaises(ValueError): current_packet((501,0))
        self.assertEqual(slew_codes((0,0),(.5,-.5),.005),(10,-10))
        with self.assertRaises(ValueError): slew_codes((0,0),(.1,.1),.025)
        for word in (6,7,15):
            self.assertEqual(control_packet(word),FRAME.pack(0x601,8,struct.pack('<BHBH2x',0x2b,0x6040,0,word)))
        with self.assertRaises(ValueError): control_packet(0x80)

    def fixture(self):
        d={OBJECTS[k][0]:dict(value=OBJECTS[k][2] or 0) for k in READ_KEYS}
        d['statusword']=dict(value=0x15271527,words=status_words(0x15271527))
        d['input_x0_function']['value']=9
        d['quick_stop_left_ms']['value']=10
        d['quick_stop_right_ms']['value']=10
        return d

    def test_configuration(self):
        d=self.fixture()
        check_configuration(d) # watchdog 0 preserved, physical stop attested externally
        for k,v in [('digital_input_levels',1),('mode_display',3),('rpdo0_right',0),
                    ('input_x0_function',0),('quick_stop_left_ms',20)]:
            d=self.fixture()
            d[k]['value']=v
            with self.assertRaises(RuntimeError): check_configuration(d)
        d=self.fixture()
        d['statusword']['words']=status_words(0x00080008)
        with self.assertRaises(RuntimeError): check_configuration(d)

    def test_freshness_and_speed(self):
        t=Trial(None)
        t.data={k:(1.,(0,0)) for k in ('velocity','current','position')}
        t.fresh(1.005,stationary=True)
        with self.assertRaises(RuntimeError): t.fresh(1.04)
        t.data['velocity']=(1.,(10,0))
        with self.assertRaises(RuntimeError): t.fresh(1.005)

    def test_stop_even_if_zero_send_fails(self):
        t=Trial(None)
        t.owned=True
        t.send=Mock(side_effect=OSError('send failure'))
        t.wait=Mock()
        t.control=Mock()
        t.read=Mock(return_value={'words':status_words(0x00400040)})
        t.stop()
        t.control.assert_called_once_with(6,cleanup=True)
        self.assertFalse(t.stop_report['zero_sent'])
        self.assertTrue(t.stop_report['disable_ack'])
        self.assertFalse(t.owned)
        t.stop()
        t.control.assert_called_once()

    def test_lifted_pulse_simulated_clock_and_transport(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        now=[10.]
        t=Trial(None)
        t.send=Mock()
        t.control=Mock()
        t.read=Mock(side_effect=[dict(words=status_words(0x15271527)),dict(value=0)])
        t.fresh=Mock()
        def wait(deadline):
            now[0]=deadline
            t.data={k:(now[0],(0,0)) for k in ('velocity','current','position')}
        t.wait=wait
        with patch('wheel_current_trial.time.monotonic',side_effect=lambda:now[0]):
            t.run(SimpleNamespace(amps=.2,hold=.5,wheel='right',sign=1))
        self.assertEqual([c.args[0] for c in t.control.call_args_list],[6,7,15])
        self.assertTrue(t.samples)
        self.assertEqual(t.samples[-1][4:6],(0,0))
        self.assertLessEqual(max(r[4] for r in t.samples),.2)
        self.assertGreater(max(r[4] for r in t.samples),.19)
        self.assertTrue(all(r[5]==0 for r in t.samples))
        self.assertLess(t.samples[-1][0],1.0)
