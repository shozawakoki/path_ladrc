import struct
import unittest
from can_config_read import FRAME, OBJECTS, request, parse_response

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
        status=FRAME.pack(0x581,8,struct.pack('<BHBI',0x4b,0x6041,0,0x40))
        self.assertEqual(receive(Bus(status),time.monotonic()+.1,(0x6041,0))['value'],0x40)
        with self.assertRaises(RuntimeError):
            receive(Bus(status),time.monotonic()+.1)
        self.assertIsNone(receive(Bus(status),time.monotonic()-1,(0x6041,0)))

    def test_status_width(self):
        for command,width in [(0x43,4),(0x47,3),(0x4f,1),(0x4b,2)]:
            payload=struct.pack('<BHBI',command,0x6041,0,0x12340027)
            result=parse_response(FRAME.pack(0x581,8,payload),0x6041,0)
            if width==2:
                self.assertEqual(result['value'],0x27)
            else:
                self.assertEqual(result['reported_bytes'],width)
                self.assertEqual(result['raw_hex'],payload.hex(' '))
                self.assertNotIn('value',result)
