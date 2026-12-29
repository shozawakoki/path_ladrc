"""Stationary ROS timing diagnostic. Subscriptions only. No drive interface."""
import argparse
import json
import math
import os
from pathlib import Path
import time
import yaml
from outdoor_check import Local, sample
from path_ladrc.core import Route, local, Observer, command, H
from path_ladrc.predict import WheelBridge
from path_ladrc.session import Trial
from path_ladrc.storage import Log

TOPICS=dict(joint='/joint_states',ekf='/fusion/odom',gps='/odom/UM982',
            gga='/gps_raw',odom='/odom',axle='/path_ladrc/wheel_odom')
LIMIT=dict(joint=.12,ekf=.30,gps=.50,gga=.50,odom=.12,axle=.12)


EXTRA=dict(wheel_imu='/odom/wheel_spimu',combine='/odom/combine')
LIMIT.update(wheel_imu=.15,combine=.30)


def axle_graph(node):
    def listeners(topic):
        return [x.node_name for x in node.get_subscriptions_info_by_topic(topic)
                if x.node_name=='wheel_spimu_odom' and x.node_namespace=='/']
    return (listeners(TOPICS['axle'])==['wheel_spimu_odom'] and
            not listeners(TOPICS['odom']) and
            [x.node_name for x in node.get_publishers_info_by_topic(TOPICS['axle'])]==['path_axle_check'])


def config(trial,axle=False):
    base=Path(__file__).resolve().parent
    cfg=yaml.safe_load((base/'config/trial.yaml').read_text())
    cfg.update(site='online_static',mode='shadow',permit=False,side=1.,vmax=.2,wmax=.2,
               trial=trial,topics=TOPICS,diagnostic_only=True,ages=[.30,.50,.12],
               origin_policy='relative first sample per stream, no lever arm correction',
               repos=[str(base),'~/ros2_ws/src/orange2026B','~/ros2_ws/src/UM982-RTK-GPS-Library'])
    if axle:
        cfg.update(site='online_axle',topics={**TOPICS,**EXTRA},wheel_input=TOPICS['axle'])
    return cfg


class Monitor:
    def __init__(self,c):
        self.topics=c["topics"]
        self.route=Route('straight',.2,.2,1.)
        self.trial=Trial(self.route,c)
        self.bridge=WheelBridge(c['ages'])
        self.stamps={}
        self.pose={}
        self.start=None
        self.last_utc=None
        self.fixes=0
        self.last_tick=None

    def feed(self,k,r,now):
        if k=='gga':
            if r['fix']!=4 or r['east_m'] is None or not r['utc']:
                self.fixes=0
                self.stamps.pop(k,None)
            elif r['utc']!=self.last_utc:
                self.fixes+=1
                self.last_utc=r['utc']
                self.stamps[k]=now
            return
        stamp=r['stamp_ns']
        if not self.stamps.get(k,0)<stamp<=now:
            raise ValueError(k+' clock')
        self.stamps[k]=stamp
        if k=='joint':
            self.q=r['qR'],r['qL']
            if abs(r['v'])>.02 or abs(r['omega'])>.05:
                raise ValueError('stationary check failed')
            self.bridge.push(stamp,self.q)
        else:
            self.pose[k]=r['x'],r['y'],r['yaw_rad']

    def tick(self,now,mono):
        if self.last_tick is not None:
            prev,m=self.last_tick
            if now<=prev or abs(now-prev-(mono-m))>25000000:
                raise ValueError('clock discontinuity')
        self.last_tick=now,mono
        self.waiting=[k for k in self.topics if k not in self.stamps or
                      not 0<=now-self.stamps[k]<=LIMIT[k]*1e9]
        if self.fixes<3:
            self.waiting.append('RTK UTC')
        if 'ekf' in self.stamps and not self.bridge.ready(self.stamps['ekf']):
            self.waiting.append('wheel history')
        if self.waiting:
            if self.start is not None:
                raise ValueError('stale '+str(self.waiting))
            return
        if self.start is None:
            self.start=mono
            self.origin=dict(self.pose)
        rel={k:local(p,self.origin[k],(0,0)) for k,p in self.pose.items()}
        pose,new=self.bridge.at(now,self.stamps['ekf'],rel['ekf'])
        t=(mono-self.start)*1e-9
        ages={k:(now-v)*1e-9 for k,v in self.stamps.items()}
        row=self.trial.step(t,pose,self.q,[ages[k] for k in ('ekf','gps','joint')])
        if t==0:
            self.hold=Observer(pose)
        else:
            self.hold.advance(pose,(0.,0.),row['dt'])
        r,l=command(self.hold.z,pose[2],self.route.at(0.))
        row.update(ros_ns=now,mono_ns=mono,ekf_new=int(new),hold_zero_input_R=r,
                   hold_zero_input_L=l,odom_diff_m=math.dist(rel['odom'][:2],rel['axle'][:2]))
        for k in self.topics:
            row[k+'_age']=ages[k]
        return row


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trial',type=int,required=True)
    p.add_argument('--axle',action='store_true',help='require dedicated wheel input to IMU fusion')
    a=p.parse_args()
    if a.trial<1 or os.getenv('ROS_DOMAIN_ID')!='92' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        p.error('positive trial and ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 required')
    import rclpy
    from rclpy.clock import Clock,ClockType
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    c=config(a.trial,a.axle)
    mon=Monitor(c)
    rclpy.init(args=[])
    node=rclpy.create_node('path_online_shadow',enable_rosout=False,start_parameter_services=False)
    log=Log(c,mon.route.T)
    print('NO DRIVE. Keep stationary.',log.dir,flush=True)
    gga=Local()
    stats=[]
    begin=time.monotonic_ns()
    check=0
    graph_ok=False
    reason='interrupted'
    def receive(k,msg):
        ns=node.get_clock().now().nanoseconds
        r=sample(k,msg,gga)
        log.put(k,dict(rx_ns=ns,**r))
        mon.feed(k,r,ns)
    def timer():
        nonlocal check,graph_ok
        mono=time.monotonic_ns()
        if mono>=check:
            check=mono+1000000000
            counts={k:node.count_publishers(t) for k,t in c['topics'].items()}
            graph_ok=min(counts.values())==1
            if graph_ok and a.axle and not axle_graph(node):
                graph_ok=False
                if mon.start is not None:
                    raise RuntimeError('wheel input changed')
                print('Waiting for /path_axle_check -> /wheel_spimu_odom',flush=True)
            if node.count_publishers('/cmd_vel') or max(counts.values())>1:
                raise RuntimeError('cmd_vel publisher or duplicate input '+str(counts))
            if mon.start is None:
                print('Waiting',getattr(mon,'waiting',[]),'publishers',counts,flush=True)
                if mono-begin>30000000000:
                    raise TimeoutError('startup')
                if min(counts.values())<1:
                    return
            elif min(counts.values())<1:
                raise RuntimeError('missing publisher '+str(counts))
        if not graph_ok:
            return
        row=mon.tick(node.get_clock().now().nanoseconds,mono)
        if row is not None:
            log.put('samples',row)
            stats.append((row['dt'],row['t'],row['odom_diff_m'],
                          max(abs(row['hold_zero_input_'+k]) for k in 'RL')))
    try:
        for k,t in c['topics'].items():
            typ=dict(joint=JointState,gga=String).get(k,Odometry)
            node.create_subscription(typ,t,lambda m,k=k:receive(k,m),qos_profile_sensor_data)
        steady=Clock(clock_type=ClockType.STEADY_TIME)
        node.create_timer(H,timer,clock=steady)
        while rclpy.ok() and not mon.trial.reason:
            rclpy.spin_once(node,timeout_sec=.1)
        reason=mon.trial.reason or reason
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        reason=str(exc)
        raise
    finally:
        log.close(reason)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if reason=='complete':
        report=dict(axle_input_verified=a.axle,ticks=len(stats),Hz=(len(stats)-1)/stats[-1][1],
                    max_dt_ms=max(x[0] for x in stats)*1000,
                    max_latest_odom_delta_m=max(x[2] for x in stats),
                    peak_hold_zero_input_A=max(x[3] for x in stats))
        data=json.dumps(report,indent=2)
        (log.dir/'summary.json').write_text(data+'\n')
        print(reason,data)


if __name__=='__main__':
    main()
