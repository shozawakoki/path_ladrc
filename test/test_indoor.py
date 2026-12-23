import json
import math
import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO
from types import SimpleNamespace as NS
from indoor_check import analyze, values, report, TOPICS, R
from path_ladrc.storage import Log


def data(moving=True):
    result={k:[] for k in TOPICS}
    for n in range(1001):
        sec=n*.005
        row=dict(stamp_ns=1700000000000000000+n*5000000)
        v=float(moving and 1.5<sec<=3.5)
        x=max(0.,min(2.,sec-1.5)) if moving else 0.
        result['joint'].append(dict(**row,posR=x/R,posL=x/R,v=v,omega=0.,
                                    qR=v/R,qL=v/R,effortR=math.nan,effortL=0.))
        result['imu'].append(dict(**row,theta=math.remainder(3.14+sec*.001,2*math.pi),
                                  gyro_z=.001))
        if n%4==0:
            for k,f in [('odom',1.),('wheel_imu',.45)]:
                result[k].append(dict(**row,v=v,x=7.,y=5+x*f))
    return result


class IndoorTest(unittest.TestCase):
    def test_stationary(self):
        a=analyze(data(False),'static')
        self.assertAlmostEqual(a['yaw_change_rad'],.005)
        self.assertEqual(a['joint']['v']['abs_max'],0.)
        self.assertEqual(a['joint']['effortR']['n'],0)
        self.assertEqual(a['warnings'],[])
        self.assertNotIn('observed_scale',a)
        self.assertTrue(analyze(data(),'static')['warnings'])

    def test_actual_vs_configured(self):
        a=analyze(data(),'straight',2.)
        self.assertAlmostEqual(a['distance_m']['encoder_position'],2.)
        self.assertAlmostEqual(a['distance_m']['encoder_velocity'],2.)
        self.assertAlmostEqual(a['distance_m']['wheel_imu_position'],.9)
        self.assertAlmostEqual(a['observed_scale'],.45)
        self.assertAlmostEqual(a['candidate_scale'],1.)
        self.assertAlmostEqual(analyze(data(),'straight',.9)['candidate_scale'],.45)

    def test_invalid_trials(self):
        d=data()
        del d['joint'][300:310]
        r=analyze(d,'straight',2.)
        self.assertIn('gap_joint',r['warnings'])
        self.assertNotIn('candidate_scale',r)
        d=data()
        d['imu'][100]['theta']=2.
        d['joint'][5]['v']=-.5
        self.assertIn('not_stationary_start',analyze(d,'straight')['warnings'])
        self.assertIn('heading_excursion',analyze(d,'straight')['warnings'])
        d['imu'][1]['stamp_ns']=d['imu'][0]['stamp_ns']
        with self.assertRaises(ValueError):
            analyze(d,'straight',2.)

    def test_joint_order(self):
        msg=NS(name=['left_wheel_joint','right_wheel_joint'],velocity=[0.,1.],
               position=[3.,4.],effort=[5.,6.])
        r=values('joint',msg)
        self.assertEqual(r['posR'],4.)
        self.assertEqual(r['effortL'],5.)
        self.assertGreater(r['omega'],0.)

    def test_csv(self):
        with tempfile.TemporaryDirectory() as root:
            cfg=dict(root=root,site='indoor',shape='straight',condition='diagnostic',
                     trial=1,mode='straight',repos=[])
            log=Log(cfg,5.)
            for k,rows in data().items():
                for r in rows:
                    log.put(k,r)
            log.close('complete')
            with redirect_stdout(StringIO()):
                report(log.dir,2.)
            result=json.loads((log.dir/'calibration.json').read_text())
            self.assertAlmostEqual(result['observed_scale'],.45)


def spin_data(sign):
    d=data(False)
    rate=sign*math.pi/4
    from path_ladrc.core import L
    for key,rows in d.items():
        for row in rows:
            t=(row['stamp_ns']-rows[0]['stamp_ns'])/1e9
            h=rate*max(0.,min(2.,t-1.5))
            w=rate if 1.5<t<=3.5 else 0.
            if key=='joint':
                row.update(posR=h*L/(2*R),posL=-h*L/(2*R),omega=w,
                           qR=w*L/(2*R),qL=-w*L/(2*R))
            else:
                row['theta']=math.remainder(sign*3.05+h,2*math.pi)
                row['gyro_z' if key=='imu' else 'omega']=w
    return d


class TurnTest(unittest.TestCase):
    def test_signed_angles_across_wrap(self):
        for s,side in [(1,'left'),(-1,'right')]:
            result=analyze(spin_data(s),'turn',direction=side)
            self.assertEqual(result['warnings'],[])
            a=result['turn']
            self.assertNotIn('error_deg',a)
            self.assertNotIn('candidate_scale',result)
            for v in a['angle_deg'].values():
                self.assertAlmostEqual(v,90*s)
            self.assertAlmostEqual(a['wheel_travel_m']['right'],s*.354*math.pi/4)
            self.assertAlmostEqual(a['wheel_travel_m']['left'],-s*.354*math.pi/4)

    def test_turn_faults(self):
        d=spin_data(1)
        d['joint'][400]['v']=.2
        faults=analyze(d,'turn',direction='right')['warnings']
        for k in ('wheel_direction','yaw_direction','turn_reversed','center_speed'):
            self.assertIn(k,faults)
        with self.assertRaises(ValueError):
            analyze(d,'turn',direction='left',measured_deg=-90)
        with self.assertRaises(ValueError):
            analyze(d,'turn',distance=2.,direction='left')

    def test_turn_report(self):
        with tempfile.TemporaryDirectory() as root:
            cfg=dict(root=root,site='indoor',shape='turn_right',condition='diagnostic',
                     trial=1,mode='turn',direction='right',repos=[])
            log=Log(cfg,5.)
            for k,rows in spin_data(-1).items():
                for r in rows:
                    log.put(k,r)
            log.close('complete')
            with redirect_stdout(StringIO()):
                report(log.dir,measured_deg=-89.)
            result=json.loads((log.dir/'calibration.json').read_text())
            self.assertAlmostEqual(result['turn']['error_deg']['imu_yaw'],-1.)
