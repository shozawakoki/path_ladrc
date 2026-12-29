import unittest
from shadow_timing import stream,stats


class Timing(unittest.TestCase):
    def test_gap(self):
        a=[dict(rx_ns=t*10**6,stamp_ns=s*10**6) for t,s in
           [(5,1),(500,499),(701,599),(710,699),(1200,1199)]]
        r=stream(a,510000000,800000000)
        self.assertEqual(r['rx_gt150ms'],1)
        self.assertEqual(r['stamp_gt150ms'],0)
        self.assertEqual(r['header_to_rx_ms']['max'],102)
        self.assertEqual(r['peak_rx_gap_end_s'],.191)

    def test_invalid(self):
        with self.assertRaises(ValueError):
            stats([-1])
        with self.assertRaises(ValueError):
            stream([],1,2)
