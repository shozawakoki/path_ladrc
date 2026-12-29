from types import SimpleNamespace
import unittest
from compare_ekf import diagnostics


class Startup(unittest.TestCase):
    def test_missing_and_silent(self):
        m=SimpleNamespace(get_publishers_info_by_topic=lambda t: [] if t=='a' else [1])
        d=diagnostics(m,['a','b','c'],{'a':0,'b':0,'c':4},{'input':[]})
        self.assertEqual(d['no_publisher'],['a'])
        self.assertEqual(d['no_data_yet'],['b'])
        self.assertEqual(d['reliable_total']['input'],0)
