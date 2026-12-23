import math
import re
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, NavSatFix, Imu
from std_msgs.msg import String
from .orange import gga_quality
from tf2_msgs.msg import TFMessage
from std_srvs.srv import Trigger
from .core import Route, wheels, local, H
from .session import Trial
from .storage import Log
from .predict import WheelBridge


def validate(c):
    if c['mode'] not in ('manual','shadow') or c['permit'] is not False:
        raise PermissionError('disabled or no commissioned hardware adapter')
    if not re.fullmatch('[A-Za-z0-9_-]+',c['site'] or '') or not isinstance(c['trial'],int) or c['trial']<1:
        raise ValueError('site/trial')
    if c['mode']=='manual' and c['condition']=='payload':
        raise ValueError('use flat reference')
    if c['condition'] not in ('flat','payload','grass'):
        raise ValueError('condition')
    if c['condition']=='payload' and (not c['mass_kg'] or c['mass_kg']<=0 or len(c['mount_xyz_m'])!=3):
        raise ValueError('payload')
    for k in ['frame','ekf','gps','joint','names','signs','repos']:
        if not c[k]:
            raise ValueError(k)
    for k,n in [('origin',3),('ekf_offset',2),('gps_offset',2),('ages',3)]:
        if len(c[k] or [])!=n or not all(map(math.isfinite,c[k])):
            raise ValueError(k)
    if not 0<c['min_dt']<H<c['max_dt']<=.025 or min(c['ages'])<=0:
        raise ValueError('timing')
    if c.get('upstream'):
        if (set(c['upstream'])!={'imu','odom','wheel_imu','combine'} or
                not c.get('gps_raw') or not 0<c['upstream_age']<math.inf):
            raise ValueError('Orange upstream')
        if c.get('mapping_checked') is not True:
            raise ValueError('confirm joint names, signs, frame and offsets first')
    if c['mode']=='shadow' and any(not c[k] for k in ('vmax','wmax')):
        raise ValueError('set reference limits')


def xyz(pos,q):
    if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.01:
        raise ValueError('quaternion')
    h=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    return pos.x,pos.y,h


class Recorder(Node):
    def __init__(self):
        super().__init__('path_ladrc')
        cfg=self.declare_parameter('config','').value
        self.c=c=yaml.safe_load(Path(cfg).expanduser().read_text())
        validate(c)
        route=Route(c['shape'],c['vmax'] or 1,c['wmax'] or 1,c['side'])
        self.trial=Trial(route,c)
        self.cache={}
        self.bridge=WheelBridge(c['ages']) if c['mode']=='shadow' else None
        self.start=None
        self.gga=None
        self.upstream=c.get('upstream') or {}
        self.next_graph_check=0
        if c.get('gps_raw'):
            self.create_subscription(String,c['gps_raw'],self.receive_gga,qos_profile_sensor_data)
        for key,topic in self.upstream.items():
            self.create_subscription(Imu if key=='imu' else Odometry,topic,
                                     lambda msg,k=key:self.receive_upstream(k,msg),
                                     qos_profile_sensor_data)
        self.begin=time.monotonic_ns()
        self.clock0=self.now()
        self.last_ros=self.clock0
        for k,typ in [('ekf',TFMessage if c['tf_child'] else Odometry),
                      ('gps',Odometry),('joint',JointState),('current',JointState),
                      ('quality',NavSatFix)]:
            if c[k]:
                self.create_subscription(typ,c[k],lambda msg,key=k:self.receive(key,msg),
                                         qos_profile_sensor_data)
        self.create_service(Trigger,'~/finish',self.finish)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(H,self.tick,clock=self.steady)
        self.log=Log(c,route.T if c['mode']=='shadow' else None)
        self.get_logger().info(str(self.log.dir))

    def now(self):
        return self.get_clock().now().nanoseconds

    def finish(self,req,res):
        self.trial.stop('complete' if self.start is not None and self.c['mode']=='manual' else 'operator_abort')
        res.success=True
        res.message=self.trial.reason
        return res

    def receive_gga(self,m):
        mono=time.monotonic_ns()
        row=gga_quality(m.data)
        self.gga=(mono,row)
        self.log.put('gga',dict(recv_ns=self.now(),mono_ns=mono,**row))

    def receive_upstream(self,k,m):
        mono=time.monotonic_ns()
        now=self.now()
        stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        old=self.cache.get(k)
        if stamp<=0 or stamp>now or (old and stamp<=old[0]):
            raise ValueError(k+' clock')
        q=m.orientation if k=='imu' else m.pose.pose.orientation
        rate=m.angular_velocity.z if k=='imu' else m.twist.twist.angular.z
        row=dict(stamp_ns=stamp,recv_ns=now,mono_ns=mono,latency=(now-stamp)*1e-9,
                 gap=(stamp-old[0])*1e-9 if old else math.nan,
                 qx=q.x,qy=q.y,qz=q.z,qw=q.w,gyro_z=rate if k=='imu' else math.nan)
        if k!='imu':
            row.update(x=m.pose.pose.position.x,y=m.pose.pose.position.y,
                       linear_x=m.twist.twist.linear.x,angular_z=rate)
        self.log.put(k,row)
        self.cache[k]=(stamp,mono,None)

    def receive(self,k,m):
        c=self.c
        mono=time.monotonic_ns()
        now=self.now()
        if k in ('ekf','gps'):
            if k=='ekf' and c['tf_child']:
                matches=[x for x in m.transforms if x.child_frame_id==c['tf_child']]
                if not matches:
                    return
                if len(matches)!=1:
                    raise ValueError('TF conflict')
                m=matches[0]
                raw=xyz(m.transform.translation,m.transform.rotation)
                cov=[math.nan]*3
            else:
                raw=xyz(m.pose.pose.position,m.pose.pose.orientation)
                cov=[m.pose.covariance[i] for i in (0,7,35)]
            if m.header.frame_id!=c['frame']:
                raise ValueError(k+' frame')
            vals=local(raw,c['origin'],c[k+'_offset'])
            row=dict(map_x=raw[0],map_y=raw[1],map_yaw=raw[2],x=vals[0],y=vals[1],
                     theta=vals[2],cov0=cov[0],cov7=cov[1],cov35=cov[2])
        elif k=='quality':
            vals=(m.status.status,)
            row=dict(status=vals[0],service=m.status.service,cov0=m.position_covariance[0])
        else:
            vals=(wheels(m,c['names'],c['signs']) if k=='joint' else
                  wheels(m,c['names'],c['current_signs'],'effort'))
            row=dict(right=vals[0],left=vals[1])
        stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        old=self.cache.get(k)
        gap=(stamp-old[0])*1e-9 if old else math.nan
        self.log.put(k,dict(stamp_ns=stamp,recv_ns=now,mono_ns=mono,
                            latency=(now-stamp)*1e-9,gap=gap,**row))
        if stamp<=0 or stamp>now or (old and gap<=0) or not all(map(math.isfinite,vals)):
            raise ValueError(k+' clock/value')
        if k=='joint' and self.bridge:
            self.bridge.push(stamp,vals)
        self.cache[k]=(stamp,mono,vals)

    def tick(self):
        now=self.now()
        mono=time.monotonic_ns()
        if now<=self.last_ros:
            raise ValueError('ROS clock stopped/reversed')
        self.last_ros=now
        if abs((mono-self.begin)-(now-self.clock0))>self.c['max_dt']*1e9:
            raise ValueError('clock discontinuity')
        keys=('ekf','gps','joint')
        watched=(*keys,*self.upstream)
        if self.upstream and mono>=self.next_graph_check:
            self.next_graph_check=mono+500_000_000
            for topic in [*(self.c[k] for k in keys),*self.upstream.values(),self.c['gps_raw']]:
                if self.count_publishers(topic)>1:
                    raise ValueError('multiple publishers '+topic)
        if any(k not in self.cache for k in watched):
            if mono-self.begin>15_000_000_000:
                raise TimeoutError('startup data')
            return
        if self.upstream:
            stale=[k for k in self.upstream if (now-self.cache[k][0])*1e-9>self.c['upstream_age']]
            if self.gga is None or (mono-self.gga[0])*1e-9>self.c['ages'][1]:
                stale.append('gps_raw')
            if stale:
                if self.start is not None or mono-self.begin>15_000_000_000:
                    raise TimeoutError('stale '+','.join(stale))
                return
        if self.start is None:
            if ((self.bridge and not self.bridge.ready(self.cache['ekf'][0])) or
                any((now-self.cache[k][0])*1e-9>a for k,a in zip(keys,self.c['ages']))):
                if mono-self.begin>15_000_000_000:
                    raise TimeoutError('startup stale')
                return
            self.start=mono
            self.epoch=now
        ages=[(now-self.cache[k][0])*1e-9 for k in keys]
        current=self.cache.get('current',(0,0,(math.nan,math.nan)))[2]
        fix,_,raw=self.cache['ekf']
        pose,new=self.bridge.at(now,fix,raw) if self.bridge else (raw,fix!=getattr(self,'prev_fix',None))
        self.prev_fix=fix
        row=self.trial.step((mono-self.start)*1e-9,pose,
                            self.cache['joint'][2],ages,current)
        row.update(ekf_x=raw[0],ekf_y=raw[1],ekf_theta=raw[2],ekf_new=int(new),
                   ros_ns=now,mono_ns=mono,ros_s=(now-self.epoch)*1e-9,
                   gps_x=self.cache['gps'][2][0],gps_y=self.cache['gps'][2][1])
        if self.c.get('gps_raw'):
            g=self.gga
            row.update(gga_age=(mono-g[0])*1e-9 if g else math.nan,
                       gga_fix=g[1]['fix'] if g else -1,
                       satellites=g[1]['satellites'] if g else -1,
                       hdop=g[1]['hdop'] if g else math.nan)
        for k in (*watched,'current','quality'):
            item=self.cache.get(k)
            row[k+'_stamp']=item[0] if item else 0
            row[k+'_age']=(now-item[0])*1e-9 if item else math.nan
            row[k+'_rx_age']=(mono-item[1])*1e-9 if item else math.nan
        self.log.put('samples',row)


def main():
    rclpy.init()
    node=None
    try:
        node=Recorder()
        while rclpy.ok() and not node.trial.reason:
            rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        if node:
            node.trial.stop(type(e).__name__+' '+str(e))
        raise
    finally:
        if node:
            node.trial.stop('interrupted')
            node.log.close(node.trial.reason)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
