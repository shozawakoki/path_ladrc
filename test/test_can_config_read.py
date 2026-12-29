import struct
import unittest
from can_config_read import (FRAME, OBJECTS, CONFIG_KEYS, SAFETY_KEYS, request,
                             parse_response, status_words, status_review, safety_summary)

class ConfigTest(unittest.TestCase):
    def test_upload_only(self):
        for i,s in OBJECTS:
            ident,n,p=FRAME.unpack(request(i,s))
            self.assertEqual((ident,n,p), (0x601,8,struct.pack('<BHB4x',0x40,i,s)))
        with self.assertRaises(ValueError):
            request(0x6040,0)

    def test_response(self):
        raw=FRAME.pack(0x581,8,struct.pack('<BHBI',0x43,0x1600,1,0x60710110))
        self.assertEqual(parse_response(raw,0x1600,1)['value'],0x60710110)
        with self.assertRaises(ValueError):
            parse_response(raw,0x1600,2)
        with self.assertRaises(ValueError):
            parse_response(FRAME.pack(0x581,8,struct.pack('<BHBI',0x41,0x1600,1,0)),0x1600,1)
        abort=FRAME.pack(0x581,8,struct.pack('<BHBI',0x80,0x1600,1,0x06020000))
        self.assertIn('abort',parse_response(abort,0x1600,1))
        self.assertIsNone(parse_response(FRAME.pack(0x181,8,b''),0x1600,1))

    def test_receive_conflict_and_timeout(self):
        import time
        from can_config_read import receive
        class Bus:
            def __init__(self, packet):
                self.packet=packet
            def recv(self, n):
                return self.packet
        control=FRAME.pack(0x201,4,b'\0'*8)
        with self.assertRaises(RuntimeError):
            receive(Bus(control),time.monotonic()+.1,(0x6041,0))
        status=FRAME.pack(0x581,8,struct.pack('<BHBI',0x43,0x6041,0,0x00400040))
        self.assertEqual(receive(Bus(status),time.monotonic()+.1,(0x6041,0))['value'],0x00400040)
        with self.assertRaises(RuntimeError):
            receive(Bus(status),time.monotonic()+.1)
        self.assertIsNone(receive(Bus(status),time.monotonic()-1,(0x6041,0)))

    def test_status_width(self):
        for command,width in [(0x43,4),(0x47,3),(0x4f,1),(0x4b,2)]:
            payload=struct.pack('<BHBI',command,0x6041,0,0x12340027)
            result=parse_response(FRAME.pack(0x581,8,payload),0x6041,0)
            if width==4:
                self.assertEqual(result['value'],0x12340027)
            else:
                self.assertEqual(result['reported_bytes'],width)
                self.assertEqual(result['raw_hex'],payload.hex(' '))
                self.assertNotIn('value',result)

    def test_observed_status(self):
        raw=bytes.fromhex('81 05 00 00 08 00 00 00 43 41 60 00 27 15 27 15')
        result=parse_response(raw,0x6041,0)
        self.assertEqual(result['value'],0x15271527)
        self.assertEqual(result['words']['axis_order'],'unverified')
        for k in ('low16','high16'):
            self.assertEqual(result['words'][k]['hex'],'0x1527')
            self.assertEqual(result['words'][k]['cia402_state'],'operation_enabled')
            self.assertTrue(result['words'][k]['bit2_operation_enabled'])
        self.assertEqual(status_review(result),'reported_operation_enabled_or_quick_stop')
        self.assertIsNone(status_review({'words':status_words(0x00400040)}))
        self.assertIsNotNone(status_review({'words':status_words(0x00400027)}))
        self.assertIsNotNone(status_review({'words':status_words(0x00400007)}))
        self.assertEqual(status_review({'width_mismatch':True}),'statusword_unverified')

    def test_safety_group(self):
        self.assertEqual(len(CONFIG_KEYS),20)
        self.assertEqual(len(SAFETY_KEYS),12)
        self.assertEqual(set(CONFIG_KEYS)&set(SAFETY_KEYS),{(0x6041,0),(0x605a,0)})
        for key in SAFETY_KEYS:
            _,width,_=OBJECTS[key]
            cmd={1:0x4f,2:0x4b,4:0x43}[width]
            payload=struct.pack('<BHBI',cmd,*key,7)
            self.assertEqual(parse_response(FRAME.pack(0x581,8,payload),*key)['value'],7)
            with self.assertRaises(ValueError):
                request(0x2000,9)

    def test_safety_summary_not_permission(self):
        o={OBJECTS[k][0]:{'value':0} for k in SAFETY_KEYS}
        s=safety_summary(o)
        self.assertIn('nonzero_documented_watchdog_time_not_confirmed',s['review'])
        self.assertIn('estop_function_not_confirmed',s['review'])
        o['communication_timeout_ms']['value']=500
        o['input_x0_function']['value']=9
        o['digital_input_levels']['value']=2
        o['digital_input_polarity']['value']=1
        s=safety_summary(o)
        self.assertEqual(s['review'],[])
        self.assertEqual(s['input_raw_bits'],[0,1])
        self.assertEqual(s['input_polarity_raw_bits'],[1,0])
        self.assertEqual(s['estop_function_candidates'],['X0'])
        self.assertFalse(s['protection_verified'])
        self.assertFalse(s['drive_permission'])
        del o['io_estop_processing_raw']
        self.assertIn('some_objects_unverified',safety_summary(o)['review'])
