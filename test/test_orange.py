import ast
import math
from pathlib import Path
import unittest
import yaml
from path_ladrc.orange import gga_quality, check_stream


class OrangeTests(unittest.TestCase):
    def test_gga(self):
        msg='HDT: $GNHDT,90,T GGA: $GNGGA,000000,0,N,0,E,4,23,0.81,0,M'
        self.assertEqual(gga_quality(msg),dict(parsed=1,fix=4,satellites=23,hdop=.81))
        self.assertEqual(gga_quality(msg.replace(',4,',',0,'))['fix'],0)
        self.assertTrue(math.isnan(gga_quality(msg.replace('0.81',''))['hdop']))
        for bad in ('','GGA: $GNGGA,',msg.replace('0.81','inf'),msg.replace('23','-1')):
            self.assertFalse(gga_quality(bad)['parsed'])

    def test_missing_duplicate_stale(self):
        self.assertEqual(check_stream(['one'],10,.01,.1,set()),[])
        for pub,n,age in [([],0,1),(['a','b'],10,.05),(['a'],1,.01),(['a'],10,.5)]:
            self.assertTrue(check_stream(pub,n,age,.1,set()))

    def test_profile(self):
        c=yaml.safe_load(Path('config/orange2026b.yaml').read_text())
        self.assertEqual(c['mode'],'disabled')
        for k in ['mapping_checked','permit','current','gps_offset','ekf_offset','origin']:
            self.assertFalse(c[k])
        self.assertEqual(c['upstream']['combine'],'/odom/combine')
        self.assertEqual(c['upstream']['wheel_imu'],'/odom/wheel_spimu')

    def test_sensor_only(self):
        src=Path('launch/orange_sensors.launch.py').read_text()
        nodes=[x for x in ast.walk(ast.parse(src)) if isinstance(x,ast.Call)
               and getattr(x.func,'id','')=='Node']
        names={arg.value.value for x in nodes for arg in x.keywords if arg.arg=='executable'}
        self.assertEqual(names,{'ekf_myself_gps','odom_combination','gnss_odom_publisher_ttyUSB',
                                'cxd5602pwbimu_node','initial_yaw_corrector','wheel_spimu_odom',
                                'imu_filter_madgwick_node'})
        for f in ['node.py','probe.py']:
            self.assertNotIn('create_publisher',Path('path_ladrc',f).read_text())

    def test_indoor_topics(self):
        from path_ladrc.probe import probe_topics
        indoor=probe_topics('imu','odom','j','raw',indoor=True)
        full=probe_topics('imu','odom','j','raw')
        self.assertEqual(set(full)-set(indoor),{'/gps_raw','/odom/UM982',
                                                 '/odom/combine','/fusion/odom'})
        self.assertEqual(len(indoor),6)
        self.assertEqual(indoor['/joint_states'],'j')
        self.assertEqual(indoor['/odom/wheel_spimu'],'odom')
        self.assertIn('publisher_count=2',check_stream(['jsp','jsb'],3038,.01,.12,set()))

    def test_local_receiver_inspection(self):
        from inspect_um982 import evidence
        self.assertEqual(evidence('# create_publisher(String,"/gps_raw",1)'),(False,False))
        self.assertEqual(evidence('n.create_publisher(String,"/gps_raw",1)'),(True,True))
        self.assertEqual(evidence('n.create_publisher(Fix,"gps/fix",1)'),(True,False))
        self.assertEqual(evidence('n.create_subscription(String,"gps_raw",cb,1)'),(False,True))

    def test_wheel_scale_fixed(self):
        tree=ast.parse(Path('launch/orange_sensors.launch.py').read_text())
        values=[ast.literal_eval(k.value) for k in ast.walk(tree)
                if isinstance(k,ast.keyword) and k.arg=='scale_factor']
        self.assertEqual(values,[1.0])
        arg=next(x for x in ast.walk(tree) if isinstance(x,ast.Call)
                 and getattr(x.func,'id','')=='DeclareLaunchArgument'
                 and getattr(x.args[0],'value','')=='wheel_scale')
        settings={k.arg:ast.literal_eval(k.value) for k in arg.keywords}
        self.assertEqual(settings['choices'],['1.0'])
        self.assertEqual(settings['default_value'],'1.0')
