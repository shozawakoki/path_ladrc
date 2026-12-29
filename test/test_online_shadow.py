import unittest
from online_shadow import Monitor,config,TOPICS


def push(m,i):
    ns=1000000000+5000000*i
    r=dict(stamp_ns=ns,qR=0.,qL=0.,v=0.,omega=0.,x=3.,y=5.,yaw_rad=.7,
           fix=4,utc=str(i),east_m=0.)
    for k in TOPICS:
        if i%dict(joint=1,odom=4,axle=4).get(k,20)==0:
            m.feed(k,r,ns)
    return m.tick(ns,ns)


class Online(unittest.TestCase):
    def test_stationary(self):
        m=Monitor(config(1))
        for i in range(40):
            self.assertIsNone(push(m,i))
        for i in range(40,2916):
            row=push(m,i)
            self.assertEqual(row['hold_zero_input_R'],0.)
            self.assertTrue(row['appliedL']!=row['appliedL'])
        self.assertEqual(m.trial.reason,'complete')
        self.assertIsNone(m.trial.driver)

    def test_stale(self):
        m=Monitor(config(1))
        for i in range(41):
            push(m,i)
        with self.assertRaisesRegex(ValueError,'stale'):
            m.tick(1400000000,1400000000)

    def test_moving(self):
        with self.assertRaisesRegex(ValueError,'stationary'):
            Monitor(config(1)).feed('joint',dict(stamp_ns=1,qR=1.,qL=1.,v=.064,omega=0.),1)
