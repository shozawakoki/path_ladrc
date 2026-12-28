"""Passive GNSS/IMU survey. No drive, no sensor configuration, no brake release."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
from statistics import fmean
import time
from path_ladrc.orange import gga_quality
from path_ladrc.storage import Log
from indoor_check import values, TOPICS as INDOOR
from path_ladrc.core import R, L

TOPICS={'gga':'/gps_raw','imu':'/imu/spresense/inityaw','gps':'/odom/UM982'}


FULL={**TOPICS,**INDOOR,'combine':'/odom/combine','ekf':'/fusion/odom'}


def angle(raw, side, latitude):
    signs='NS' if latitude else 'EW'
    if side not in tuple(signs) or len(raw.split('.')[0])!=(4 if latitude else 5):
        raise ValueError('GGA coordinate format')
    deg,minute=divmod(float(raw),100)
    if not (0<=minute<60 and 0<=deg+minute/60<=(90 if latitude else 180)):
        raise ValueError('GGA range')
    return math.radians(deg+minute/60)*(1 if side==signs[0] else -1)


class Local:
    def __init__(self):
        self.origin=None

    def decode(self,data):
        q=gga_quality(data)
        q.update(utc='',east_m=None,north_m=None)
        if q['fix']!=4:
            return q
        try:
            f=data.split('GGA:',1)[1].strip().split(',')
            lat=angle(f[2],f[3],True)
            lon=angle(f[4],f[5],False)
            if not f[1] or not math.isfinite(float(f[1])):
                return q
            q['utc']=f[1]
        except (IndexError,ValueError):
            return q
        if self.origin is None:
            self.origin=lat,lon
        p,l=self.origin
        e2=.00669437999014
        den=1-e2*math.sin(p)**2
        q['east_m']=6378137/math.sqrt(den)*math.cos(p)*math.remainder(lon-l,math.tau)
        q['north_m']=6378137*(1-e2)/den**1.5*(lat-p)
        return q


def sample(key,m,local):
    if key=='gga':
        return local.decode(m.data)
    stamp=m.header.stamp
    if key=='joint':
        return dict(stamp_ns=stamp.sec*10**9+stamp.nanosec,**values(key,m))
    pose=m if key=='imu' else m.pose.pose
    q=pose.orientation
    norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
    if not .9<norm<1.1:
        raise ValueError('invalid quaternion '+key)
    out=dict(stamp_ns=stamp.sec*10**9+stamp.nanosec,
             yaw_rad=math.atan2(2*(q.w*q.z+q.x*q.y),norm-2*(q.y*q.y+q.z*q.z)))
    if key=='imu':
        out.update(gyro_z=m.angular_velocity.z)
    else:
        out.update(x=pose.position.x,y=pose.position.y)
    if not all(map(math.isfinite,out.values())):
        raise ValueError('invalid '+key)
    return out


def summary(folder,mode,seconds,distance,topics=TOPICS):
    result={}
    for k in topics:
        with (folder/(k+'.csv')).open() as file:
            rows=list(csv.DictReader(file))
        ts=[float(r['t']) for r in rows]
        if len(ts)<2 or ts[-1]<=ts[0]:
            raise ValueError('insufficient '+k)
        gaps=[b-a for a,b in zip(ts,ts[1:])]
        if max(ts[0],seconds-ts[-1],max(gaps))>1.:
            raise ValueError('gap >1s '+k)
        result[k]=dict(n=len(ts),rx_hz=(len(ts)-1)/(ts[-1]-ts[0]),
                       max_rx_gap_ms=1000*max(gaps))
        if k!='gga':
            stamps=[int(r['stamp_ns']) for r in rows]
            result[k]['stamp_errors']=sum(b<=a for a,b in zip(stamps,stamps[1:]))+int(stamps[0]<=0)
        if k=='joint':
            dr,dl=[R*(float(rows[-1][f])-float(rows[0][f])) for f in ('posR','posL')]
            result[k].update(right_m=dr,left_m=dl,signed_center_m=(dr+dl)/2,
                             yaw_change_deg=math.degrees((dr-dl)/L),effort_unit='unverified')
            if mode=='straight':
                result[k]['error_m']=(dr+dl)/2-distance
            continue
        if k=='imu':
            h=[float(r['yaw_rad']) for r in rows]
            result[k]['yaw_change_deg']=math.degrees(math.fsum(
                math.remainder(b-a,math.tau) for a,b in zip(h,h[1:])))
            continue
        if k=='gga':
            valid=[r for r in rows if r['east_m'] and r['north_m']]
            result[k].update(fix4_fraction=sum(r['fix']=='4' for r in rows)/len(rows),
                usable_fix4=len(valid),distinct_fix_epochs=len({r['utc'] for r in valid}))
            rows=valid
        fields=('east_m','north_m') if k=='gga' else ('x','y')
        points=[(float(r['t']),float(r[fields[0]]),float(r[fields[1]])) for r in rows]
        def center(ps):
            return fmean(p[1] for p in ps),fmean(p[2] for p in ps)
        if len(points)<2:
            result[k]['warning']='insufficient valid coordinates'
            continue
        if mode=='static':
            mean=center(points)
            radii=sorted(math.dist(p[1:],mean) for p in points)
            result[k]['radius_p95_m']=radii[math.ceil(.95*len(radii))-1]
            result[k]['radius_max_m']=max(radii)
        first=[p for p in points if p[0]<=5]
        last=[p for p in points if p[0]>=seconds-5]
        if any(len(w)<2 or w[-1][0]-w[0][0]<3 for w in (first,last)):
            result[k]['warning']='insufficient endpoint coverage'
            continue
        d=math.dist(center(first),center(last))
        result[k]['endpoint_displacement_m']=d
        if mode=='straight':
            result[k]['error_m']=d-distance
    if result['gga']['distinct_fix_epochs']<2:
        raise ValueError('insufficient distinct RTK fixed epochs')
    if result['gga']['usable_fix4']!=result['gga']['n'] or any(
            v.get('warning') or v.get('stamp_errors') for v in result.values()):
        result['review']='Check fix quality, coordinates and sensor stamps before use'
    return result


def record(a):
    if os.environ.get('ROS_DOMAIN_ID')!='92' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise SystemExit('Use bash outdoor.sh')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from sensor_msgs.msg import Imu, JointState
    from nav_msgs.msg import Odometry
    rclpy.init(args=[])
    node=Node('outdoor_check',enable_rosout=False,start_parameter_services=False)
    log=None
    local=Local()
    last={}
    epochs=set()
    reason='interrupted'
    start=None
    def receive(k,m):
        now=time.monotonic()
        last[k]=now
        row=sample(k,m,local)
        if k=='gga' and start is None:
            if row['east_m'] is None:
                epochs.clear()
            else:
                epochs.add(row['utc'])
        if start is not None and now-start<=a.seconds:
            log.put(k,dict(t=now-start,rx_ns=node.get_clock().now().nanoseconds,**row))
    try:
        topics=FULL if a.wheels else TOPICS
        print('Required inputs:',topics,flush=True)
        for k in topics:
            typ={'gga':String,'imu':Imu,'joint':JointState}.get(k,Odometry)
            node.create_subscription(typ,topics[k],lambda m,k=k:receive(k,m),qos_profile_sensor_data)
        print('Waiting for GGA fix=4, UM982 and IMU. Keep stationary.',flush=True)
        deadline=time.monotonic()+90
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            now=time.monotonic()
            if all(now-last.get(k,-1e9)<1 for k in topics) and len(epochs)>=3:
                break
            if now>deadline:
                raise TimeoutError(f'inputs={list(last)}, distinct consecutive fix epochs={len(epochs)}')
        if not rclpy.ok():
            return
        cfg=dict(mode=a.mode,site='outdoor',shape=a.shape or a.mode,condition='manual_wheels' if a.wheels else 'handpush',
                 root='~/ladrc_trials',trial=a.trial,seconds=a.seconds,distance=a.distance,
                 topics=topics,repos=[str(Path(__file__).resolve().parent),
                 '~/ros2_ws/src/orange2026B','~/ros2_ws/src/cxd5602pwbimu'])
        log=Log(cfg,None)
        local=Local()
        start=time.monotonic()
        print('RECORDING',log.dir,flush=True)
        next_check=start
        while rclpy.ok() and time.monotonic()-start<a.seconds:
            rclpy.spin_once(node,timeout_sec=.02)
            now=time.monotonic()
            if now>=next_check:
                next_check=now+.5
                for k,topic in topics.items():
                    if node.count_publishers(topic)!=1 or now-last[k]>1.:
                        raise RuntimeError('missing, duplicated or stale '+topic)
        if rclpy.ok():
            reason='complete'
    except KeyboardInterrupt:
        pass
    except Exception as e:
        reason=str(e)
        raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if log:
            log.close(reason)
    if reason=='complete':
        s=summary(log.dir,a.mode,a.seconds,a.distance,topics)
        data=json.dumps(s,indent=2,allow_nan=False)
        (log.dir/'summary.json').write_text(data+'\n')
        print(data)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['static','straight','turn','path'])
    p.add_argument('--wheels',action='store_true',help='require encoder, odometry and EKF streams')
    p.add_argument('--trial',type=int,required=True)
    p.add_argument('--seconds',type=int,default=120)
    p.add_argument('--distance',type=float)
    p.add_argument('--shape',choices=['straight','square','circle'])
    a=p.parse_args()
    if a.trial<1 or a.seconds<15 or (a.mode=='straight' and not (a.distance and 0<a.distance<1e4)):
        p.error('positive trial, at least 15 seconds, straight requires --distance in m')
    if (a.mode=='path') != bool(a.shape):
        p.error('use --shape only and always for path')
    record(a)
