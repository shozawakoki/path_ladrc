import unittest
from indoor_line import Line, simulate, HEADER
from indoor_line_report import metrics


class IndoorMeter(unittest.TestCase):
    def test_profiles(self):
        for meter in [False,True]:
            l=Line(direct_8a=True,one_meter=meter)
            simulate(l)
            self.assertEqual(l.end,23.75 if meter else 10.625)
            self.assertAlmostEqual(l.x,l.route.side,places=3)
            rows=[dict(zip(HEADER.split(','),r)) for r in l.rows]
            meta={'result':'COMPLETE'}
            m=metrics(rows[:-1],meta,l.route)
            self.assertIsNone(m['final_mean_mm'])
            self.assertEqual(m['final_samples'],199)
            meta['terminal_observation']=rows[-1]
            m=metrics(rows[:-1],meta,l.route)
            self.assertEqual(m['arrival'],'REACHED')
            self.assertLess(m['final_mean_mm'],1.)
            self.assertLess(m['Epath_mm'],1.)
            self.assertEqual(metrics(rows[:5]+rows[12:-1],meta,l.route)['arrival'],'NA')
