import unittest
from types import SimpleNamespace as NS
from online_shadow import axle_graph,config,TOPICS,EXTRA


class AxleInput(unittest.TestCase):
    def test_exclusive(self):
        fused=NS(node_name='wheel_spimu_odom',node_namespace='/')
        subs={TOPICS['axle']:[fused],TOPICS['odom']:[]}
        source=NS(node_name='path_axle_check')
        graph=NS(get_subscriptions_info_by_topic=subs.get,
                 get_publishers_info_by_topic=lambda topic:[source])
        self.assertTrue(axle_graph(graph))
        subs['/odom'].append(fused)
        self.assertFalse(axle_graph(graph))
        subs['/odom'].clear()
        source.node_name='other'
        self.assertFalse(axle_graph(graph))

    def test_profiles(self):
        c=config(1,True)
        self.assertEqual(c['topics'],{**TOPICS,**EXTRA})
        self.assertEqual(c['wheel_input'],TOPICS['axle'])
        self.assertEqual(config(1)['topics'],TOPICS)
        self.assertFalse(c['permit'])

    def test_eight_inputs(self):
        from online_shadow import Monitor
        m=Monitor(config(2,True))
        for i in range(2916):
            ns=1000000000+5000000*i
            row=dict(stamp_ns=ns,qR=0.,qL=0.,v=0.,omega=0.,x=3.,y=5.,yaw_rad=.7,
                     fix=4,utc=str(i),east_m=0.)
            for k in m.topics:
                if i%dict(joint=1,odom=4,axle=4,wheel_imu=4).get(k,20)==0:
                    m.feed(k,row,ns)
            out=m.tick(ns,ns)
        self.assertEqual(m.trial.reason,'complete')
        self.assertIn('combine_age',out)
        self.assertIn('wheel_imu_age',out)
