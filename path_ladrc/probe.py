"""Observe an existing Orange graph. No drive commands or hardware access."""
import argparse
import math
import time
from collections import Counter
from functools import partial
from .orange import check_stream, gga_quality
from .core import wheels


def probe_topics(imu,odom,joint,raw,indoor=False):
    topics={'/joint_states':joint,'/odom':odom,'/imu/spresense':imu,
            '/imu/spresense/madgwick':imu,'/imu/spresense/inityaw':imu,
            '/odom/wheel_spimu':odom}
    if not indoor:
        topics.update({'/gps_raw':raw,'/odom/UM982':odom,
                       '/odom/combine':odom,'/fusion/odom':odom})
    return topics


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from sensor_msgs.msg import Imu, JointState
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage
    p=argparse.ArgumentParser()
    p.add_argument('--seconds',type=float,default=15.)
    p.add_argument('--indoor',action='store_true',
                   help='Check wheel and IMU only. Skip GNSS, combination and EKF.')
    a=p.parse_args()
    if not 2<=a.seconds<=300:
        p.error('2 to 300 seconds')
    topics=probe_topics(Imu,Odometry,JointState,String,a.indoor)
    if a.indoor:
        print('INDOOR: wheel and IMU only. GNSS, combination and EKF not tested.')
    rclpy.init(args=[])
    n=Node('path_ladrc_probe',enable_rosout=False,start_parameter_services=False)
    counts=Counter()
    first,last,stamp,peak_gap={},{},{},Counter()
    errors={k:set() for k in topics}
    fixes=Counter()
    tf_hits=0
    names=set()
    efforts=0
    sat=None

    def observe(k,m):
        nonlocal efforts,sat
        t=time.monotonic()
        first.setdefault(k,t)
        if k in last:
            peak_gap[k]=max(peak_gap[k],t-last[k])
        last[k]=t
        counts[k]+=1
        if k=='/gps_raw':
            q=gga_quality(m.data)
            fixes[q['fix']]+=1
            if not q['parsed'] or q['fix']==0:
                errors[k].add('invalid_or_no_fix')
            return
        h=m.header
        ts=h.stamp.sec*10**9+h.stamp.nanosec
        if ts<=0 or ts<=stamp.get(k,-1) or ts>n.get_clock().now().nanoseconds:
            errors[k].add('clock')
        stamp[k]=ts
        if k=='/joint_states':
            names.update(m.name)
            for attr in ['velocity','effort']:
                try:
                    pair=wheels(m,['right_wheel_joint','left_wheel_joint'],[1,1],attr)
                    if not all(map(math.isfinite,pair)):
                        raise ValueError()
                    if attr=='effort':
                        efforts+=1
                except (ValueError,IndexError):
                    if attr=='velocity':
                        errors[k].add('wheel_names_or_velocity')
        if topics[k] is Odometry:
            if h.frame_id!='odom':
                errors[k].add('frame='+h.frame_id)
            q=m.pose.pose.orientation
            norm=sum(v*v for v in (q.x,q.y,q.z,q.w))
            if not abs(norm-1)<=.01 or not all(map(math.isfinite,
                    [m.pose.pose.position.x,m.pose.pose.position.y])):
                errors[k].add('pose')
            if k=='/odom/UM982':
                sat=m.pose.covariance[0]

    def tf_callback(m):
        nonlocal tf_hits
        if any(v.header.frame_id=='odom' and v.child_frame_id=='base_footprint'
               for v in m.transforms):
            tf_hits+=1

    try:
        for k,typ in topics.items():
            n.create_subscription(typ,k,partial(observe,k),qos_profile_sensor_data)
        n.create_subscription(TFMessage,'/tf',tf_callback,qos_profile_sensor_data)
        end=time.monotonic()+a.seconds
        while time.monotonic()<end and rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.05)
        now=time.monotonic()
        failed=False
        for k in topics:
            pubs=[v.node_namespace.rstrip('/')+'/'+v.node_name
                  for v in n.get_publishers_info_by_topic(k)]
            age=now-last.get(k,-math.inf)
            timeout={'/joint_states':.12,'/fusion/odom':.3}.get(k,.5)
            reason=check_stream(pubs,counts[k],age,timeout,errors[k])
            if k=='/joint_states' and '/joint_state_publisher' in pubs:
                reason.append('check_joint_state_publisher_source')
            if peak_gap[k]>timeout:
                reason.append('gap_over_limit')
            failed|=bool(reason)
            dt=last.get(k,0)-first.get(k,0)
            rate=(counts[k]-1)/dt if dt>0 else 0.
            print(f"{k} {rate:.2f} Hz  n={counts[k]} max_gap={peak_gap[k]*1000:.1f} ms "
                  f"pub={pubs} {' '.join(reason) or 'OK'}")
        print('joint names:',sorted(names),'finite effort pairs (unit unverified):',efforts)
        if not a.indoor:
            print('GGA fix counts:',dict(fixes),'UM982 cov[0] (satellites):',sat)
        print('odom -> base_footprint messages:',tf_hits)
        print('/tf publishers (all edges):',
              [v.node_namespace.rstrip('/')+'/'+v.node_name
               for v in n.get_publishers_info_by_topic('/tf')])
        print('CHECK INPUTS' if failed else 'Streams present. No motor or calibration checks.')
        if failed:
            raise SystemExit(2)
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
