import csv
import json
import math
import tempfile
import unittest
from pathlib import Path

from dry_report import analyze, FIELDS, RUN_FIELDS
from dry_monitor import reference
from path_ladrc.core import H, L, R


class DryReport(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        (self.directory/'meta.json').write_text(json.dumps(dict(cfg=dict(mode='dry', synthetic=True))))
        (self.directory/'status.json').write_text(json.dumps(dict(complete=True,reason='complete')))

    def fixture(self, direction):
        rows = []
        for n in range(1, (2473 if direction else 1938)+1):
            ref = reference(direction, n*H)
            r = dict.fromkeys(FIELDS+RUN_FIELDS, 0.)
            r.update(stamp_ns=1700000000000000000+n*5000000, seq=n, phase=1, t=n*H, dt=H,
                     direction=direction, x=ref.x_ref, y=ref.y_ref, yaw=ref.theta_ref,
                     v=ref.v_ref, omega=ref.omega_ref,
                     qR=(ref.v_ref+L*ref.omega_ref/2)/R, qL=(ref.v_ref-L*ref.omega_ref/2)/R)
            rows.append(r)
        rows.append(dict(rows[-1], phase=2, dt=0., stamp_ns=rows[-1]['stamp_ns']+5000000))
        return rows

    def save(self, rows):
        with (self.directory/'dry.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)

    def test_three_routes(self):
        for d in (0,1,-1):
            self.save(self.fixture(d))
            s = analyze(self.directory)
            self.assertEqual(s['ticks'], 2473 if d else 1938)
            self.assertAlmostEqual(s['rate_Hz'], 200.)
            self.assertEqual(s['dt_ms']['min'], 5.)
            self.assertLess(max(s['motion_rmse'].values()), 1e-12)
            self.assertAlmostEqual(s['end_yaw_error_deg'], 0.)
            self.assertAlmostEqual(s['wheels']['R']['travel_m'], d*math.pi*L/4 if d else .5)
            self.assertAlmostEqual(s['wheels']['L']['travel_m'], -d*math.pi*L/4 if d else .5)

    def test_invalid(self):
        rows = self.fixture(0)
        for key, value in [('seq', 5), ('dt', 0.), ('simR', 'nan'), ('stamp_ns', 0)]:
            original = rows[2][key]
            rows[2][key] = value
            self.save(rows)
            with self.assertRaises(ValueError):
                analyze(self.directory)
            rows[2][key] = original
        self.save(rows[:-1])
        with self.assertRaises(ValueError):
            analyze(self.directory)
        self.save(rows)
        (self.directory/'status.json').write_text('{"complete":false}')
        with self.assertRaises(ValueError):
            analyze(self.directory)
