import unittest
from types import SimpleNamespace as NS
from dry_monitor import decode, Trace, NAMES


def sample(seq=1,phase=1):
    fields=dict(position=0.,velocity=0.,sim_applied_a=0.,dry_phase=phase,
                dry_ack=seq,dry_direction=0,sim_requested_a=0.,dry_time=seq*.005)
    return NS(joint_names=list(reversed(NAMES)),
              interface_values=[NS(interface_names=list(fields),values=list(fields.values()))
                                for _ in range(2)])


class Monitor(unittest.TestCase):
    def test_names_and_fields(self):
        m=sample()
        m.interface_values[0].values[0]=.3
        self.assertEqual(decode(m)[1]['position'],.3)
        for index,bad in [(2,.6),(4,2),(5,1),(1,float('nan'))]:
            m=sample()
            m.interface_values[0].values[index]=bad
            with self.assertRaises(ValueError):
                decode(m)
        m=sample()
        m.joint_names[1]=m.joint_names[0]
        with self.assertRaises(ValueError):
            decode(m)

    def test_cycle_gap(self):
        tr=Trace()
        first=tr.read(*decode(sample()))
        self.assertEqual(first['residual_A'],0.)
        missing=tr.read(*decode(sample(3)))
        self.assertEqual(missing['missing'],1)
        self.assertEqual(missing['residual_A'],'')
        with self.assertRaises(ValueError):
            tr.read(*decode(sample(3)))
        terminal=tr.read(*decode(sample(1938,2)))
        self.assertEqual(terminal['missing'],1936)

    def test_reject_bad_stop_and_wrong_current(self):
        for phase in (2,3):
            with self.assertRaises(ValueError):
                Trace().read(*decode(sample(1,phase)))
        m=sample()
        m.interface_values[0].values[2]=.1
        with self.assertRaises(ValueError):
            Trace().read(*decode(m))
