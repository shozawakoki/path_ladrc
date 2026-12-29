"""Live CAN receive-only feedback bridge for the reviewed ZLAC configuration.

No NMT, SDO, CAN transmit, or actuator topics. ROS topics are diagnostic only.
"""
import argparse
import csv
import datetime
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import time

from can_observe import decode, counters, summarize
from wheel_odom import Axle

NAMES = ['right_wheel_joint', 'left_wheel_joint']
SCALE = math.tau / 4096
# Independent receive ages. Match the reviewed 30 ms speed/current watchdog.
LIMIT_NS = {'velocity':30_000_000, 'current':30_000_000, 'position':120_000_000}


def count_delta(new, old):
    return (int(new)-int(old)+2**31) % 2**32-2**31


class Feedback:
    def __init__(self):
        self.axle = Axle()
        self.raw_pos = None
        self.counts = [0, 0]
        self.last = {}
        self.position = None

    def feed(self, kind, r, l, ns):
        if kind not in LIMIT_NS:
            return None, None
        if ns <= self.last.get(kind, 0):
            raise ValueError('non-increasing '+kind+' receipt stamp')
        if kind == 'position':
            if self.raw_pos is not None:
                for i, (a, b) in enumerate(zip((r, l), self.raw_pos)):
                    self.counts[i] += count_delta(a, b)
            self.raw_pos = (r, l)
            self.position = self.counts[0]*SCALE, -self.counts[1]*SCALE
            odom = self.axle.update(ns, *self.position)
            value = self.position
        else:
            value, odom = (r, l), None
        self.last[kind] = ns
        return value, odom

    def ages(self, ns):
        return {k: (ns-self.last[k])/1e6 if k in self.last else None for k in LIMIT_NS}


def review(report):
    reasons = []
    if report['observation'] != 'TPDO_OBSERVED':
        reasons.append(report['observation'])
    if report['unexpected_dlc']:
        reasons.append('unexpected_dlc')
    if any(v != 0 for k,v in report['counter_delta'].items()
           if k in ('rx_dropped','rx_errors','tx_errors','tx_packets')):
        reasons.append('interface_counters')
    for k, limit in LIMIT_NS.items():
        group = report[k]
        if group['n'] < 2 or any(group.get(field, math.inf) is None or
                                 group.get(field, math.inf) > limit/1e6
                                 for field in ('first_ms','max_rx_gap_ms','tail_ms')):
            reasons.append(k+'_timing')
    return reasons


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds', type=int, default=15, choices=range(5,61), metavar='5..60')
    a = p.parse_args()
    if os.getenv('ROS_LOCALHOST_ONLY')!='1' or os.getenv('ROS_DOMAIN_ID')!='95':
        raise SystemExit('use isolated local domain 95')
    import rclpy
    from sensor_msgs.msg import JointState
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    rclpy.init(args=[])
    node = rclpy.create_node('path_can_feedback')
    topics = {'position':'/joint_states', 'velocity':'/path_ladrc/can_velocity',
              'current':'/path_ladrc/can_current', 'odom':'/path_ladrc/wheel_odom'}
    pub = {k:node.create_publisher(String if k=='current' else Odometry if k=='odom'
                                  else JointState,v,10) for k,v in topics.items()}
    out = Path.home()/'ladrc_trials'/'can_feedback'/datetime.datetime.now(
        datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    out.mkdir(parents=True)
    print('CAN RECEIVE ONLY / ROS diagnostic publishers',out,flush=True)
    rows, values, odoms = [], [], []
    published = dict.fromkeys(topics,0)
    feedback = Feedback()
    result = {}
    start = time.monotonic_ns()
    duration = a.seconds*10**9
    try:
        before = counters('can0')
        with socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus:
            bus.bind(('can0',))
            bus.settimeout(.1)
            start = time.monotonic_ns()
            stop = start+duration
            last_ros, last_mono = None, None
            last_graph = 0
            while rclpy.ok() and time.monotonic_ns()<stop:
                try:
                    raw = bus.recv(72)
                except socket.timeout:
                    continue
                ns = time.monotonic_ns()
                stamp = node.get_clock().now()
                ros = stamp.nanoseconds
                if ns>stop:
                    break
                if last_ros is not None and (ros<last_ros or abs(ros-last_ros-(ns-last_mono))>25_000_000):
                    raise RuntimeError('ROS and monotonic clock discontinuity')
                last_ros,last_mono = ros,ns
                item = decode(raw)
                ident, payload, kind, r, l = item
                rows.append((ns-start,*item))
                if kind=='control_candidate':
                    raise RuntimeError('control candidate on CAN: '+hex(ident))
                if kind=='unexpected_dlc':
                    raise RuntimeError('unexpected TPDO length: '+hex(ident))
                if ns-last_graph>1_000_000_000:
                    duplicate = [v for v in topics.values() if node.count_publishers(v)>1]
                    if duplicate:
                        raise RuntimeError('duplicate ROS publishers '+str(duplicate))
                    last_graph=ns
                value, odom = feedback.feed(kind,r,l,ns)
                if value is None:
                    continue
                values.append((ns-start,ros,kind,*value))
                if kind=='current':
                    msg=String()
                    msg.data=json.dumps(dict(stamp_ns=ros, names=NAMES, unit='A',
                                             amps=list(value),source='TPDO1_0x281'))
                else:
                    msg=JointState()
                    msg.header.stamp=stamp.to_msg()
                    msg.name=NAMES
                    if kind=='velocity':
                        msg.velocity=list(value)
                    else:
                        msg.position=list(value)
                pub[kind].publish(msg)
                published[kind]+=1
                if odom is not None:
                    x,y,h,v,w=odom
                    msg=Odometry()
                    msg.header.stamp=stamp.to_msg()
                    msg.header.frame_id='path_wheel_origin'
                    msg.child_frame_id='base_footprint'
                    msg.pose.pose.position.x=x
                    msg.pose.pose.position.y=y
                    msg.pose.pose.orientation.z=math.sin(h/2)
                    msg.pose.pose.orientation.w=math.cos(h/2)
                    msg.twist.twist.linear.x=v
                    msg.twist.twist.angular.z=w
                    pub['odom'].publish(msg)
                    published['odom']+=1
                    odoms.append((ns-start,ros,x,y,h,v,w))
                if len(rows)>=250000:
                    raise RuntimeError('capture limit')
        if not rclpy.ok():
            raise RuntimeError('interrupted')
        after=counters('can0')
        result=summarize(rows,duration,{k:after[k]-v for k,v in before.items()})
        reasons=review(result)
        result.update(result='FEEDBACK_REVIEW' if reasons else 'FEEDBACK_OBSERVED',
                      review=reasons)
    except (ValueError, RuntimeError, OSError, KeyboardInterrupt) as exc:
        result.update(result='INCOMPLETE',error=repr(exc))
    finally:
        result.update(mode='receive_only_diagnostic',drive_state='unknown',
                      published=published, position_rad=feedback.position,
                      axle_end=odoms[-1][2:5] if odoms else None,
                      git=subprocess.run(['git','rev-parse','HEAD'],cwd=Path(__file__).resolve().parent,
                                         capture_output=True,text=True).stdout.strip())
        for file,header,data in [
            ('frames.csv','rx_elapsed_ns,id_decimal,payload_hex,kind,R,L',rows),
            ('feedback.csv','rx_elapsed_ns,ros_ns,kind,R,L',values),
            ('axle.csv','rx_elapsed_ns,ros_ns,x,y,yaw,v,omega',odoms)]:
            with (out/file).open('w',newline='') as f:
                writer=csv.writer(f)
                writer.writerow(header.split(','))
                writer.writerows(data)
        s=json.dumps(result,indent=2)
        (out/'summary.json').write_text(s+'\n')
        print(s,flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if result['result']!='FEEDBACK_OBSERVED':
        raise SystemExit(2)


if __name__=='__main__':
    main()
