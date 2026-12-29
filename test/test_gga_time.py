import unittest
from outdoor_check import Local, epoch_stats, ready


class TimeTest(unittest.TestCase):
    def test_repeated(self):
        local=Local()
        rows=[local.decode('GGA: $GNGGA,000000.00,3500.001,N,13900.000,E,4,27,1,M') for _ in range(10)]
        s=epoch_stats(rows)
        self.assertEqual(s['distinct_fix_epochs'],1)
        self.assertEqual(s['repeated_utc_pairs'],9)
        self.assertFalse(ready({'000000.00'},False))
        self.assertTrue(ready(set(),True))

    def test_missing(self):
        row=Local().decode('GGA: $GNGGA,,3500.001,N,13900.000,E,4,27,1,M')
        self.assertEqual(epoch_stats([row])['missing_utc'],1)
        self.assertTrue(ready({'000000','000001','000002'},False))
