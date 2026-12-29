"""ROS sensor input and exclusive CAN transport for outdoor_route.py."""
import csv
import fcntl
import json
import math
import os
import signal
import select
import sys
import socket
import struct
import threading
import time

from antenna import AXLE_GPS, OFFSET
from courtyard_ekf import FixGate
from field_checks import phase
from indoor_line import Drive, request, current_packet, status_enabled, counters
from outdoor_check import FULL, Local, sample
from path_ladrc.core import H, local, velocity
from path_ladrc.predict import WheelBridge

AXLE='/path_ladrc/wheel_odom'
LIMIT=dict(imu=.03,ekf=.30,gps=.50,gga=.50,combine=.30,wheel_imu=.15,stats=5.)
TOPICS={k:FULL[k] for k in LIMIT if k!='stats'}
TOPICS['stats']='/path_ladrc/ekf_stats'
TOPICS['gps_axle']=AXLE_GPS
LIMIT['gps_axle']=LIMIT['gps']


def check_geometry(stats):
    if (stats.get('position_point')!='axle' or stats.get('gnss_offset_m')!=list(OFFSET)
            or stats.get('gnss_topic')!=AXLE_GPS):
        raise ValueError('GNSS geometry mismatch; restart courtyard-sensors')


def graph(node):
    bad=[k for k,t in TOPICS.items() if node.count_publishers(t)!=1]
    if node.count_publishers(AXLE)!=1 or node.count_publishers('/cmd_vel') or node.count_publishers('/joint_states'):
        bad.append('ownership')
    if not any(s.node_name=='wheel_spimu_odom' for s in node.get_subscriptions_info_by_topic(AXLE)):
        bad.append('wheel input')
    def combines(topic):
        return sum(s.node_name=='odom_combination' for s in node.get_subscriptions_info_by_topic(topic))
    if combines(AXLE_GPS)!=1 or combines(TOPICS['gps']):
        bad.append('GNSS axle remap')
    return bad


class Sensors:
    def __init__(self,node,log,cfg):
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu
        self.node,self.log,self.cfg=node,log,cfg
        self.pub=node.create_publisher(Odometry,AXLE,10)
        self.msg=Odometry
        self.latest={}
        self.imu_angle=None
        self.imu_total=0.
        self.gate=FixGate()
        self.geo=Local()
        self.bad=['discovery']
        self.error=None
        self.active=False
        self.fixes=0
        self.updates=None
        self.last_update=None
        for k,t in TOPICS.items():
            typ=dict(gga=String,stats=String,imu=Imu).get(k,Odometry)
            node.create_subscription(typ,t,lambda m,key=k:self.receive(key,m),qos_profile_sensor_data)
        node.create_timer(.25,self.check)
        self.checked=0.

    def check(self):
        self.bad=graph(self.node)
        self.checked=time.monotonic()
        if self.active and self.bad:
            self.error='publishers '+str(self.bad)

    def receive(self,k,m):
        try:
            ns=time.time_ns()
            if k=='stats':
                stats=json.loads(m.data)
                if stats['mode']!='no_geographic_exclusion':
                    raise ValueError('EKF mode')
                check_geometry(stats)
                n=stats['gps_update']
                if self.updates is not None and n>self.updates:
                    self.last_update=ns
                self.updates=n
                row=dict(stamp_ns=ns,data=m.data)
            else:
                row=sample(k,m,self.geo)
            if k=='gga':
                row.update(stamp_ns=ns)
                ok=self.gate.accept(m.data,time.monotonic()) and row['east_m'] is not None
                self.fixes=self.fixes+1 if ok else 0
                if not ok and self.active:
                    self.error='RTK '+self.gate.reason
            name={'ekf':'ekf_map','gps':'gps_antenna_map','gps_axle':'gps_axle_map'}.get(k,k)
            self.log.put(name,dict(rx_ns=ns,**row))
            stamp=row['stamp_ns']
            if not self.latest.get(k,{}).get('stamp_ns',0)<stamp<=ns:
                raise ValueError(k+' stamp')
            if k=='imu':
                angle=row['yaw_rad']
                if self.imu_angle is not None:
                    self.imu_total+=math.remainder(angle-self.imu_angle,math.tau)
                self.imu_angle=angle
                row=dict(row,unwrapped=self.imu_total)
            self.latest[k]=row
        except Exception as e:
            if self.active or self.log.err:
                self.error=repr(e)
            self.latest.pop(k,None)

    def snapshot(self):
        rows=self.latest.copy()
        ns=time.time_ns()
        ages={k:(ns-r['stamp_ns'])*1e-9 for k,r in rows.items()}
        bad=[k for k,d in LIMIT.items() if not 0<=ages.get(k,math.inf)<=d]
        if self.fixes<3 or not self.last_update or ns-self.last_update>5e9:
            bad.append('RTK/EKF updates')
        if self.error: raise RuntimeError(self.error)
        if bad or self.bad or time.monotonic()-self.checked>.75:
            raise RuntimeError('inputs '+str(bad+self.bad))
        self.diagnostic=(rows['imu']['unwrapped'],rows['gga']['fix'],rows['gga']['satellites'])
        return ns,rows['ekf'],ages

    def publish(self,axle,ns,q):
        m=self.msg()
        m.header.stamp.sec,m.header.stamp.nanosec=divmod(ns,10**9)
        m.header.frame_id='path_wheel_origin'
        m.child_frame_id='base_footprint'
        p=m.pose.pose
        p.position.x,p.position.y=axle.x,axle.y
        p.orientation.z,p.orientation.w=math.sin(axle.h/2),math.cos(axle.h/2)
        m.twist.twist.linear.x,m.twist.twist.angular.z=velocity(*q)
        self.pub.publish(m)


class Outdoor(Drive):
    # Wheel angular speed limit for the 1 m/s outdoor profile.
    max_speed = 1.30 / 0.064
    closing=False
    count=0

    def send(self,raw):
        if not self.armed: raise RuntimeError('shadow transmission forbidden')
        super().send(raw)
        self.count+=1
        t,data=self.tx.pop()
        try:
            self.log.put('tx',dict(elapsed=t,frame=data))
        except Exception as e:
            if not self.closing: raise
            self.cleanup_error=repr(e)

    def recv(self,deadline,response=False,cleanup=False):
        raw=super().recv(deadline,response,cleanup)
        if self.rx:
            t,ident,payload,k,r,l=self.rx.pop()
            if cleanup: return raw
            ns=time.time_ns()
            self.log.put('rx',dict(elapsed=t,stamp_ns=ns,can_id=ident,data=payload,kind=k))
            if k=='velocity':
                self.bridge.push(ns,(r,l))
                self.log.put('joint',dict(stamp_ns=ns,right=r,left=l))
            if k=='position' and 'velocity' in self.data:
                self.sensors.publish(self.feedback.axle,ns,self.data['velocity'][1])
        return raw

    def prepare(self,cfg,info):
        from outdoor_route import anchor
        deadline=time.monotonic()+90
        report=0
        while True:
            self.wait(time.monotonic()+.05)
            try:
                _,row,_=self.sensors.snapshot()
                self.fresh(time.monotonic(),True)
                if not self.bridge.ready(row['stamp_ns']): raise RuntimeError('wheel history')
                break
            except RuntimeError as e:
                if time.monotonic()>deadline or self.sensors.error: raise
                if time.monotonic()>report:
                    print('Waiting stationary',e,flush=True)
                    report=time.monotonic()+5
        self.sensors.active=True
        if self.armed:
            print('Stationary inputs ready. Enter GO within 30 s to begin, Ctrl+C to cancel.',flush=True)
            timeout=time.monotonic()+30
            while not select.select([sys.stdin],[],[],0)[0]:
                self.wait(time.monotonic()+.02)
                self.sensors.snapshot()
                self.fresh(time.monotonic(),True)
                if time.monotonic()>=timeout: raise RuntimeError('GO timeout')
            if sys.stdin.readline().strip()!='GO': raise RuntimeError('cancelled')
            self.preflight()
        self.sensors.snapshot()
        after=counters('can0')
        if after['tx_packets']-self.before['tx_packets']!=self.count:
            raise RuntimeError('CAN ownership')
        if self.armed:
            if self.read((0x2003,0))['value']&1: raise RuntimeError('X0 active')
            self.owned=self.driving=True
            self.send(current_packet((0,0)))
            for word in (6,7,15):
                self.sensors.snapshot()
                self.fresh(time.monotonic(),True)
                if self.read((0x2003,0))['value']&1: raise RuntimeError('X0 active')
                self.control(word)
            if not status_enabled(self.read((0x6041,0))): raise RuntimeError('not enabled')
            self.wait(time.monotonic()+.1)
            if self.read((0x2003,0))['value']&1: raise RuntimeError('X0 active')
        self.fresh(time.monotonic(),True)
        # Freeze the transform before t=0. Convert the complete stream after shutdown.
        _,r,_=self.sensors.snapshot()
        cfg['origin']=anchor((r['x'],r['y'],r['yaw_rad']),cfg['ekf_offset'])
        info['origin']=cfg['origin']


    def follow_route(self,c,info):
        print('Starting', 'stationary shadow' if c.shadow else 'route',flush=True)
        start=due=time.monotonic()
        poll=0
        previous=None
        while True:
            self.wait(due)
            now=time.monotonic()
            ns,r,ages=self.sensors.snapshot()
            imu,fix_type,sv=self.sensors.diagnostic
            enc=self.feedback.axle.h
            if previous is None:
                imu0,enc0=imu,enc
                start=due=now
                info.update(start_ns=ns,start_elapsed=now-self.origin)
            elif abs((ns-previous)*1e-9-(now-last))>.005:
                raise RuntimeError('clock jump')
            previous,last=ns,now
            t=now-start
            self.fresh(now,not self.armed)
            if self.pending and now-self.pending[1]>.03: raise RuntimeError('SDO stale')
            cfg=self.sensors.cfg
            fix=local((r['x'],r['y'],r['yaw_rad']),cfg['origin'],cfg['ekf_offset'])
            pose,new=self.bridge.at(ns,r['stamp_ns'],fix)
            info['observation']=dict(t=t,pose=pose,ekf_stamp_ns=r['stamp_ns'])
            codes=c.step(t,pose,self.data['velocity'][1])
            terminal=t>=c.route.T+5
            send=self.armed and not terminal
            if send:
                if time.monotonic()-now>.005: raise RuntimeError('late calculation')
                self.send(c.driver.packet(codes))
                c.commit(codes)
            di,de=math.degrees(imu-imu0),math.degrees(enc-enc0)
            self.log.put('samples',dict(**c.row,ros_ns=ns,sent=int(send),new_fix=int(new),
                segment=phase(c.route,t),imu_delta_deg=di,encoder_delta_deg=de,
                imu_minus_encoder_deg=di-de,fix_type=fix_type,satellites=sv,
                ekf_stamp_ns=r['stamp_ns'],meas_R_A=self.data['current'][1][0],
                meas_L_A=self.data['current'][1][1],posR=self.feedback.position[0],
                posL=self.feedback.position[1],**{k+'_age':v for k,v in ages.items()},
                **{k+'_age':now-v[0] for k,v in self.data.items()}))
            if terminal: return
            if send and not self.pending and t>=poll*.02 and t<c.route.T+4.95:
                key=(0x2003 if poll%2==0 else 0x6041,0)
                self.pending=(key,now)
                self.send(request(*key))
                poll+=1
            due+=H
            if due<=now: due=now+H


def session(c,log,cfg,info,s):
    with open('/tmp/path_ladrc_wheel_current.lock','a') as lock, socket.socket(
            socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        bus.setsockopt(socket.SOL_CAN_RAW,2,struct.pack('=I',0x1fffffff))
        bus.bind(('can0',))
        bus.setblocking(False)
        d=Outdoor(bus)
        d.sensors,d.log,d.armed=s,log,not c.shadow
        d.bridge=WheelBridge(cfg['ages'])
        d.before=counters('can0')
        try:
            d.prepare(cfg,info)
            d.follow_route(c,info)
        finally:
            d.closing=True
            signal.signal(signal.SIGINT,signal.SIG_IGN)
            signal.signal(signal.SIGTERM,signal.SIG_IGN)
            d.stop()
            info.update(stop=d.stop_report,objects=d.objects,tx_frames=d.count)
            info['counter_delta']={k:v-d.before[k] for k,v in counters('can0').items()}
        if d.armed and not all(d.stop_report.get(k) for k in
                ('zero_sent','disable_ack','stationary_observed','operation_disabled_reported')):
            raise RuntimeError('stop unverified')
        if hasattr(d,'cleanup_error'): raise RuntimeError(d.cleanup_error)
        delta=info['counter_delta']
        if delta['tx_packets']!=d.count or any(delta[k] for k in ('rx_dropped','rx_errors','tx_errors')):
            raise RuntimeError('CAN counters')


def live(c,log,cfg,info):
    if os.getenv('ROS_DOMAIN_ID')!='92' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('require local domain 92')
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('path_outdoor_route')
    s=Sensors(node,log,cfg)
    worker=threading.Thread(target=rclpy.spin,args=(node,),daemon=True)
    worker.start()
    try:
        session(c,log,cfg,info,s)
    finally:
        rclpy.shutdown()
        worker.join(timeout=2)
        node.destroy_node()
        path=log.dir/'meta.json'
        meta=json.loads(path.read_text())
        meta.update(cfg=cfg,topics=TOPICS)
        path.write_text(json.dumps(meta,indent=2))


def convert_ekf(folder,cfg):
    if cfg['origin'] is None:
        return
    convert_stream(folder,'ekf_map','ekf',cfg['origin'],cfg['ekf_offset'])
    if cfg.get('correction')=='before_fusion':
        convert_stream(folder,'gps_axle_map','gps',cfg['origin'],(0,0))


def convert_stream(folder,source,target,origin,offset):
    with (folder/(source+'.csv')).open() as src, (folder/(target+'.csv')).open('x',newline='') as dst:
        w=csv.writer(dst)
        w.writerow(['stamp_ns','x','y','theta'])
        for row in csv.DictReader(src):
            pose=tuple(float(row[k]) for k in ('x','y','yaw_rad'))
            w.writerow([row['stamp_ns'],*local(pose,origin,offset)])
