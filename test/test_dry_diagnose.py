import csv
import json
import tempfile
import unittest
from pathlib import Path

from dry_diagnose import diagnose, gaps
from dry_monitor import Trace


def record(seq,phase=1):
    state = dict(dry_direction=1, dry_time=seq*.005, dry_ack=seq, dry_phase=phase,
                 position=0., velocity=0., sim_applied_a=0., sim_requested_a=0.)
    return state


class Diagnostic(unittest.TestCase):
    def make_rows(self):
        tr = Trace()
        rows = []
        for seq,phase in [(2,1),(3,1),(6,1),(2473,2)]:
            r = record(seq,phase)
            rows.append(dict(stamp_ns=seq*5000000,**tr.read(r,r)))
        return rows

    def test_gaps_are_not_periods(self):
        s = gaps(self.make_rows())
        self.assertEqual(s['observed_single_periods'],1)
        self.assertAlmostEqual(s['observed_single_dt_ms']['max'],5.)
        self.assertEqual([(e['first'],e['last']) for e in s['gap_events']],
                         [(1,1),(4,5),(7,2473)])
        self.assertIsNone(s['gap_events'][0]['stamp_gap_ms'])
        self.assertTrue(s['gap_events'][-1]['next_is_terminal'])

    def test_invalid(self):
        for change in [dict(missing=9),dict(phase=2),dict(t=-1),dict(seq=2)]:
            rows = self.make_rows()
            rows[1].update(change)
            with self.assertRaises(ValueError):
                gaps(rows)

    def test_legacy(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'meta.json').write_text(json.dumps(dict(cfg=dict(synthetic=True,mode='dry'))))
            (d/'status.json').write_text(json.dumps(dict(reason='incomplete_telemetry',complete=False)))
            rows = self.make_rows()
            with (d/'dry.csv').open('w', newline='') as file:
                writer=csv.DictWriter(file,fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
            self.assertIsNone(diagnose(d)['controller'])
            self.assertFalse((d/'dry_summary.json').exists())
