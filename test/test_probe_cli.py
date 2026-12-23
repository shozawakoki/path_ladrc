"""Exercise probe with fake graph endpoints, without ROS or a live driver."""
from contextlib import redirect_stdout
from io import StringIO
import sys
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch
from path_ladrc import probe


class IndoorProbeTests(unittest.TestCase):
    def run_probe(self,indoor,duplicate):
        clock=[0.]
        callbacks={}
        def spin(node,timeout_sec):
            clock[0]+=.01
            for topic,cb in callbacks.items():
                if topic=='/tf':
                    cb(NS(transforms=[]))
                elif topic=='/joint_states' or topic.startswith('/imu') or topic in ('/odom','/odom/wheel_spimu'):
                    q=NS(x=0.,y=0.,z=0.,w=1.)
                    cb(NS(header=NS(frame_id='odom',stamp=NS(sec=1,nanosec=round(clock[0]*1e8))),
                          name=['left_wheel_joint','right_wheel_joint'],velocity=[0.,0.],
                          effort=[0.,0.],pose=NS(pose=NS(orientation=q,position=q))))
        def publishers(k):
            if k in ('/gps_raw','/odom/UM982','/odom/combine','/fusion/odom'):
                return []
            sources=[NS(node_namespace='/',node_name='joint_state_broadcaster')]
            if k=='/joint_states' and duplicate:
                sources.append(NS(node_namespace='/',node_name='joint_state_publisher'))
            return sources

        node=NS(create_subscription=lambda typ,k,cb,qos:callbacks.update({k:cb}),
                get_clock=lambda:NS(now=lambda:NS(nanoseconds=3*10**9)),
                get_publishers_info_by_topic=publishers,destroy_node=lambda:None)
        modules={}
        for key in ['rclpy','rclpy.node','rclpy.qos','std_msgs.msg','sensor_msgs.msg',
                    'nav_msgs.msg','tf2_msgs.msg']:
            modules[key]=ModuleType(key)
        api=modules['rclpy']
        api.init=lambda args:None
        api.ok=lambda:True
        api.spin_once=spin
        api.shutdown=lambda:None
        modules['rclpy.node'].Node=lambda *a,**kw:node
        modules['rclpy.qos'].qos_profile_sensor_data=object()
        for k,n in [('std_msgs','String'),('sensor_msgs','Imu'),('sensor_msgs','JointState'),
                    ('nav_msgs','Odometry'),('tf2_msgs','TFMessage')]:
            setattr(modules[k+'.msg'],n,object())
        args=['probe','--seconds','2']+(['--indoor'] if indoor else [])
        out=StringIO()
        with patch.dict(sys.modules,modules),patch.object(sys,'argv',args),redirect_stdout(out),patch.object(probe,'time',NS(monotonic=lambda:clock[0])):
            try:
                probe.main()
            except SystemExit as e:
                return e.code,out.getvalue()
        return 0,out.getvalue()

    def test_indoor_only_accepts_single_source(self):
        code,report=self.run_probe(True,False)
        self.assertEqual(code,0)
        self.assertNotIn('/gps_raw',report)
        code,report=self.run_probe(True,True)
        self.assertEqual(code,2)
        self.assertIn('publisher_count=2',report)

    def test_default_still_requires_gnss(self):
        code,report=self.run_probe(False,False)
        self.assertEqual(code,2)
        self.assertIn('/gps_raw',report)
