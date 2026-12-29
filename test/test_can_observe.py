import ast
import inspect
import math
import struct
import unittest
import can_observe as c


def frame(ident,fmt,*args):
    data=struct.pack(fmt,*args)
    return c.decode(c.FRAME.pack(ident,len(data),data))


class Observe(unittest.TestCase):
    def test_pair(self):
        self.assertAlmostEqual(frame(0x181,'<ii',-150,300)[3],math.pi)
        self.assertAlmostEqual(frame(0x181,'<ii',-150,300)[4],math.pi/2)
        self.assertEqual(frame(0x281,'<hh',-10,-20)[3:],(-2.,1.))
        self.assertEqual(frame(0x381,'<ii',-15,42)[3:],(42,-15))
        self.assertEqual(frame(0x281,'<ii',0,0)[2],'unexpected_dlc')
        self.assertEqual(frame(0x80000181,'<ii',0,0)[2],'flagged')

    def test_summary(self):
        self.assertEqual(c.summarize([],1,{})['observation'],'NO_FRAMES')
        rows=[(n,*frame(i,f,0,0)) for n in (0,31000000) for i,(_,f,_) in c.FORMATS.items()]
        a=c.summarize(rows,100000000,{})
        self.assertEqual(a['velocity']['over30ms'],1)
        self.assertEqual(a['current']['tail_ms'],69)
        self.assertEqual(a['observation'],'TPDO_OBSERVED')
        rows.append((50000000,*frame(0x201,'<hh',0,0)))
        self.assertEqual(c.summarize(rows,100000000,{})['observation'],'BUS_ACTIVITY_REVIEW')

    def test_receiver_only(self):
        tree=ast.parse(inspect.getsource(c))
        methods={a.attr for a in ast.walk(tree) if isinstance(a,ast.Attribute)
                 and isinstance(a.value,ast.Name) and a.value.id=='bus'}
        self.assertEqual(methods,{'bind','settimeout','recv'})
