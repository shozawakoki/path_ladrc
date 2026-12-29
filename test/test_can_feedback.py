import ast
import inspect
import math
import unittest
from can_feedback import Feedback, count_delta, SCALE, review
import can_feedback as cb
from can_observe import summarize

class FeedbackTest(unittest.TestCase):
    def test_counts(self):
        self.assertEqual(count_delta(-2**31,2**31-1),1)
        self.assertEqual(count_delta(2**31-1,-2**31),-1)
        f=Feedback()
        pos,o=f.feed('position',2**31-1,-2**31,1_000_000_000)
        self.assertEqual(pos,(0,0))
        pos,o=f.feed('position',-2**31,2**31-1,1_020_000_000)
        self.assertEqual(pos,(SCALE,SCALE))
        self.assertAlmostEqual(o[0],.064*SCALE)
        self.assertAlmostEqual(o[2],0.)
        self.assertAlmostEqual(o[3],.064*SCALE/.02)

    def test_sources(self):
        f=Feedback()
        f.feed('velocity',1,2,1_001_000_000)
        f.feed('current',-.1,.2,1_003_000_000)
        self.assertEqual(f.ages(1_005_000_000),dict(velocity=4.,current=2.,position=None))
        with self.assertRaises(ValueError):
            f.feed('velocity',0,0,1_000_000_000)

    def test_no_send(self):
        tree=ast.parse(inspect.getsource(cb))
        methods={x.attr for x in ast.walk(tree) if isinstance(x,ast.Attribute) and
                 isinstance(x.value,ast.Name) and x.value.id=='bus'}
        self.assertEqual(methods,{'recv','bind','settimeout'})

    def test_timing(self):
        rows=[]
        for k in ('velocity','current','position'):
            for t in (1_000_000,6_000_000):
                rows.append((t,1,'',k,0,0))
        result=summarize(rows,10_000_000,{'tx_packets':0})
        self.assertEqual(review(result),[])
        result['velocity']['tail_ms']=31
        self.assertIn('velocity_timing',review(result))
