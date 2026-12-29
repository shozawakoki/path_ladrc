import json
import tempfile
import unittest
from pathlib import Path
from indoor_line import HEADER, Line, H, save_csv, current_packet
from indoor_line_report import report, runs


class ReportTests(unittest.TestCase):
    def test_stationary_abort(self):
        line=Line()
        sent=[]
        with self.assertRaisesRegex(RuntimeError,'sustained saturation'):
            for k in range(500):
                codes=line.tick(k*H,(0,0),(0,0),0,(0,0),(0,)*4)
                sent.append((1+k*H,current_packet(codes).hex()))
        sent.append((1+line.last,current_packet((0,0)).hex()))
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            (root/'summary.json').write_text(json.dumps(dict(mode='auto',result='ABORTED',
                ticks=len(line.rows),cap_A=.5,vmax=.1,side=.3,control_start_elapsed=1)))
            save_csv(root/'samples.csv',HEADER,line.rows)
            save_csv(root/'tx.csv','t,frame',sent)
            r=report(root)
            self.assertAlmostEqual(r['raw_replay_max_error_A'],0)
            self.assertEqual(r['wheels']['R']['sent_range_A'],[0.,.5])
            self.assertEqual(r['last_x_mm'],0)
            self.assertGreater(r['guard_saved']['longest_s'],.24)
            save_csv(root/'tx.csv','t,frame',sent[:-1])
            with self.assertRaises(ValueError): report(root)

    def test_disjoint(self):
        r=runs([0,1,2],[True,False,True],[.1,.3,.2])
        self.assertAlmostEqual(r['longest_s'],.2)
        self.assertAlmostEqual(r['total_s'],.3)
