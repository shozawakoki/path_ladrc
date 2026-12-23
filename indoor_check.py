"""Receive-only indoor measurement for Orange. Run from the source checkout."""
import argparse
import csv
import json
import hashlib
import math
from pathlib import Path
from statistics import fmean, stdev
import time

from path_ladrc.core import R, L, velocity, wheels
from path_ladrc.storage import Log

TOPICS = dict(joint='/joint_states', odom='/odom', imu='/imu/spresense/inityaw',
              wheel_imu='/odom/wheel_spimu')
NAMES = ['right_wheel_joint', 'left_wheel_joint']
# Diagnostic cutoffs, not motor safety settings.
GAPS = dict(joint=.030, odom=.080, imu=.030, wheel_imu=.080)


def yaw(q):
    if not abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.01:
        raise ValueError('invalid orientation')
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def values(k,m):
    if k=='joint':
        def pair(field):
            return wheels(m,NAMES,[1,1],field)
        qr,ql=pair('velocity')
        pr,pl=pair('position')
        er,el=pair('effort') if len(m.effort)==len(m.name) else (math.nan,math.nan)
        v,w=velocity(qr,ql)
        data=dict(qR=qr,qL=ql,posR=pr,posL=pl,v=v,omega=w,effortR=er,effortL=el)
    elif k=='imu':
        data=dict(theta=yaw(m.orientation),gyro_z=m.angular_velocity.z)
    else:
        p=m.pose.pose
        data=dict(x=p.position.x,y=p.position.y,theta=yaw(p.orientation),
                  v=m.twist.twist.linear.x,omega=m.twist.twist.angular.z)
    if not all(math.isfinite(v) for key,v in data.items() if not key.startswith('effort')):
        raise ValueError('invalid measurement '+k)
    return data


def stats(items):
    good=[v for v in items if math.isfinite(v)]
    if not good:
        return dict(n=0)
    mag=sorted(map(abs,good))
    return dict(n=len(good),mean=fmean(good),sd=stdev(good) if len(good)>1 else None,
                abs_p99=mag[math.ceil(.99*len(mag))-1],abs_max=mag[-1])


def turn_metrics(j,o,i,w,direction,measured_deg,warnings):
    sign={'left':1,'right':-1}[direction]
    def integrate(rows,key):
        return sum((b['stamp_ns']-a['stamp_ns'])*.5e-9*(a[key]+b[key])
                   for a,b in zip(rows,rows[1:]))
    def change(rows):
        return sum(math.remainder(b['theta']-a['theta'],2*math.pi)
                   for a,b in zip(rows,rows[1:]))
    dr=R*(j[-1]['posR']-j[0]['posR'])
    dl=R*(j[-1]['posL']-j[0]['posL'])
    angles=dict(encoder_position=(dr-dl)/L,encoder_rate=integrate(j,'omega'),
                odom_yaw=change(o),odom_rate=integrate(o,'omega'),
                imu_yaw=change(i),gyro_z=integrate(i,'gyro_z'),wheel_imu_yaw=change(w))
    deg={k:math.degrees(v) for k,v in angles.items()}
    if not (sign*dr>0 and sign*dl<0):
        warnings.append('wheel_direction')
    if any(sign*v<=0 for v in angles.values()):
        warnings.append('yaw_direction')
    if max(abs(r['v']) for r in j)>.05:
        warnings.append('center_speed')
    if any(sign*r['omega']<-.05 for r in j):
        warnings.append('turn_reversed')
    if any(abs(deg[k]-sign*90)>15 for k in ('imu_yaw','encoder_position')):
        warnings.append('check_turn_angle')
    result=dict(direction=direction,target_deg=sign*90,
                wheel_travel_m=dict(right=dr,left=dl),angle_rad=angles,angle_deg=deg,
                encoder_minus_imu_deg=deg['encoder_position']-deg['imu_yaw'])
    if measured_deg is not None:
        if not 0<sign*measured_deg<=180:
            raise ValueError('expected signed reference in degrees: left positive, right negative')
        result.update(measured_deg=measured_deg,
                      error_deg={k:v-measured_deg for k,v in deg.items()})
    return result


def analyze(data,mode,distance=None,direction=None,measured_deg=None):
    if (mode!='straight' and distance is not None) or (mode!='turn' and measured_deg is not None):
        raise ValueError('reference does not match trial mode')
    if mode=='turn' and direction not in ('left','right'):
        raise ValueError('missing turn direction')
    out={'mode':mode,'timing':{},'warnings':[]}
    warnings=out['warnings']
    for k in TOPICS:
        rows=data[k]
        if len(rows)<2:
            raise ValueError('insufficient '+k)
        t=[row['stamp_ns'] for row in rows]
        gaps=[(b-a)*1e-9 for a,b in zip(t,t[1:])]
        if min(gaps)<=0:
            raise ValueError('nonmonotone '+k)
        out['timing'][k]=dict(n=len(t),hz=1/fmean(gaps),max_gap_ms=max(gaps)*1000)
        if max(gaps)>GAPS[k]:
            warnings.append('gap_'+k)
    start=max(rows[0]['stamp_ns'] for rows in data.values())
    end=min(rows[-1]['stamp_ns'] for rows in data.values())
    if end-start<2_000_000_000:
        raise ValueError('less than 2 s overlap')
    out['common_seconds']=(end-start)*1e-9
    out['timing']['joint']['effort_unit']='unverified'
    cut={k:[r for r in rows if start<=r['stamp_ns']<=end] for k,rows in data.items()}
    if any(len(rows)<2 for rows in cut.values()):
        raise ValueError('insufficient data in common window')
    j,o,i,w=(cut[k] for k in ('joint','odom','imu','wheel_imu'))
    def delta(rows,key):
        return rows[-1][key]-rows[0][key]
    def displacement(rows):
        return math.hypot(delta(rows,'x'),delta(rows,'y'))
    def integral(rows,rect=False):
        return sum((b['stamp_ns']-a['stamp_ns'])*1e-9*
                   (b['v'] if rect else .5*(a['v']+b['v'])) for a,b in zip(rows,rows[1:]))
    h=[0.]
    for a,b in zip(i,i[1:]):
        h.append(h[-1]+math.remainder(b['theta']-a['theta'],2*math.pi))
    out['joint']={k:stats([r[k] for r in j]) for k in
                  ('qR','qL','v','omega','effortR','effortL')}
    out['gyro_z_rad_s']=stats([r['gyro_z'] for r in i])
    out['yaw_relative_rad']=stats(h)
    out['yaw_change_rad']=h[-1]
    d=dict(encoder_position=R*(delta(j,'posR')+delta(j,'posL'))/2,
           encoder_velocity=integral(j),odom_velocity=integral(o),
           odom_right_sum=integral(o,True),odom_position=displacement(o),
           wheel_imu_position=displacement(w))
    out['distance_m']=d
    def moving(r):
        return abs(r['v'])>.02 or abs(r['omega'])>.05
    if mode=='static':
        if any(map(moving,j)):
            warnings.append('stationary_threshold_exceeded')
    elif mode in ('straight','turn'):
        for k,a,b in [('start',start,start+1_000_000_000),('end',end-1_000_000_000,end)]:
            edge=[r for r in j if a<=r['stamp_ns']<=b]
            if not edge or any(map(moving,edge)):
                warnings.append('not_stationary_'+k)
        if mode=='turn':
            out['turn']=turn_metrics(j,o,i,w,direction,measured_deg,warnings)
            return out
        if max(map(abs,h))>.10:
            warnings.append('heading_excursion')
        if min(r['v'] for r in j)<-.02:
            warnings.append('reverse_motion')
        if min(d.values())<.1:
            warnings.append('insufficient_forward_distance')
        if distance is not None and not (math.isfinite(distance) and distance>0):
            raise ValueError('measured distance must be positive')
        if not warnings:
            out['observed_scale']=d['wheel_imu_position']/d['odom_right_sum']
            if distance is not None:
                out['measured_m']=distance
                out['error_m']={k:v-distance for k,v in d.items()}
                out['candidate_scale']=distance/d['odom_right_sum']
    else:
        raise ValueError('mode')
    return out


def report(folder,distance=None,measured_deg=None):
    cfg=json.loads((folder/'meta.json').read_text())['cfg']
    if not json.loads((folder/'status.json').read_text())['complete']:
        raise ValueError('incomplete recording')
    if cfg['mode']=='static' and distance is not None:
        raise ValueError('distance only applies to straight trials')
    data={}
    for k in TOPICS:
        with (folder/(k+'.csv')).open() as f:
            data[k]=[{a:int(b) if a.endswith('_ns') else float(b) for a,b in row.items()}
                     for row in csv.DictReader(f)]
    result=analyze(data,cfg['mode'],distance,cfg.get('direction'),measured_deg)
    text=json.dumps(result,indent=2,allow_nan=False)
    filename='summary.json' if distance is None and measured_deg is None else 'calibration.json'
    (folder/filename).write_text(text+'\n')
    print(text)
    print('Saved:',folder/filename)


def record(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu,JointState
    from nav_msgs.msg import Odometry
    root=Path(__file__).resolve().parent
    shape={'static':'stationary','straight':'straight','turn':'turn_'+str(args.direction)}[args.mode]
    cfg=dict(root=args.root,site='indoor',shape=shape,direction=args.direction,
             condition='diagnostic',trial=args.trial,mode=args.mode,repos=[str(root)],
             topics=TOPICS,names=NAMES,r=R,ell=L,gap_limits_s=GAPS,
             effort_unit='unverified',synthetic=False)
    cfg['script_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    rclpy.init(args=[])
    node=Node('path_ladrc_indoor',enable_rosout=False,start_parameter_services=False)
    log=None
    last={}
    frames={}
    reason='interrupted'

    def receive(k,m):
        mono=time.monotonic_ns()
        now=node.get_clock().now().nanoseconds
        ts=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if ts<=0 or ts>now or (k in last and ts<=last[k][0]):
            raise ValueError('stamp '+k)
        if frames.setdefault(k,m.header.frame_id)!=m.header.frame_id:
            raise ValueError('frame change '+k)
        if k in ('odom','wheel_imu') and m.header.frame_id!='odom':
            raise ValueError('expected odom frame')
        row=values(k,m)
        last[k]=(ts,mono)
        if started is not None:
            log.put(k,dict(stamp_ns=ts,recv_ns=now,mono_ns=mono,latency=(now-ts)*1e-9,**row))
    try:
        for k,topic in TOPICS.items():
            typ={'imu':Imu,'joint':JointState}.get(k,Odometry)
            node.create_subscription(typ,topic,lambda msg,key=k:receive(key,msg),
                                     qos_profile_sensor_data)
        started=None
        begin=time.monotonic()
        check=begin
        print('Waiting for four streams. Keep stationary.',flush=True)
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            now=time.monotonic()
            if now>=check:
                check=now+.25
                pubs={k:node.get_publishers_info_by_topic(v) for k,v in TOPICS.items()}
                if any(len(v)>1 for v in pubs.values()):
                    raise ValueError('duplicate publisher')
                sources={k:v[0].node_name for k,v in pubs.items() if v}
                if 'joint' in sources and sources['joint']!='joint_state_broadcaster':
                    raise ValueError('expected joint_state_broadcaster')
                fresh=all(k in last and 0<=now-last[k][1]*1e-9<.3 and
                          0<=(node.get_clock().now().nanoseconds-last[k][0])*1e-9<.3
                          for k in TOPICS)
                if started is None:
                    if len(sources)==len(TOPICS) and fresh:
                        cfg.update(frames=frames.copy(),publishers=sources)
                        log=Log(cfg,args.seconds)
                        started=time.monotonic()
                        print('RECORDING',log.dir,flush=True)
                    elif now-begin>15:
                        missing=[]
                        ros_now=node.get_clock().now().nanoseconds
                        for k,topic in TOPICS.items():
                            if k not in sources:
                                missing.append(topic+' no publisher')
                            elif k not in last:
                                missing.append(topic+' no samples')
                            else:
                                age=(ros_now-last[k][0])*1e-9
                                rx=now-last[k][1]*1e-9
                                if not (0<=age<.3 and 0<=rx<.3):
                                    missing.append(f'{topic} stamp age={age:.3f}s rx age={rx:.3f}s')
                        raise TimeoutError('startup: '+', '.join(missing))
                elif sources!=cfg['publishers'] or not fresh:
                    raise ValueError('publisher changed or stale')
            if started is not None and now-started>=args.seconds:
                reason='complete'
                break
    except KeyboardInterrupt:
        print('Recording aborted')
    except Exception as e:
        reason=type(e).__name__+' '+str(e)
        raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if log is not None:
            log.close(reason)
    if reason=='complete':
        report(log.dir)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest='mode',required=True)
    for mode in ('static','straight','turn'):
        s=sub.add_parser(mode)
        s.set_defaults(direction=None)
        if mode=='turn':
            s.add_argument('--direction',choices=['left','right'],required=True)
        s.add_argument('--seconds',type=float,default=30.)
        s.add_argument('--trial',type=int,default=1)
        s.add_argument('--root',default='~/ladrc_trials')
    s=sub.add_parser('report')
    s.add_argument('folder',type=Path)
    s.add_argument('--distance',type=float,help='independently measured axle displacement [m]')
    s.add_argument('--angle-deg',type=float,help='independent signed angle [deg], left positive')
    a=p.parse_args()
    if a.mode=='report':
        report(a.folder.expanduser(),a.distance,a.angle_deg)
    else:
        if not 5<=a.seconds<=300 or a.trial<1:
            p.error('5 to 300 seconds and positive trial index required')
        record(a)


if __name__=='__main__':
    main()
