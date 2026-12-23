"""Humble integration test. Only synthetic sensors on private, unique names."""
import argparse
import csv
import json
import math
import os
import subprocess
import sys
import tempfile
import time
import uuid
from pathlib import Path

import yaml
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Imu
from std_msgs.msg import String


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        sys.exit('Use ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 python3 ros_smoke.py')
    root=Path(__file__).resolve().parent
    folder=Path(tempfile.mkdtemp(prefix='path_ladrc_smoke_'))
    print('Synthetic test output',folder)
    name='smoke_'+uuid.uuid4().hex
    base='/'+name+'/'
    parser=argparse.ArgumentParser()
    parser.add_argument('--orange',action='store_true')
    orange=parser.parse_args().orange
    profile='orange2026b.yaml' if orange else 'trial.yaml'
    c=yaml.safe_load((root/'config'/profile).read_text())
    if orange:
        c.update(mapping_checked=True,gps_raw=base+'raw',
                 upstream={k:base+k for k in c['upstream']})
    c.update(root=str(folder),mode='shadow',site='synthetic',trial=1,
             side=.1,vmax=.2,wmax=.2,origin=[0,0,0],frame=name,
             ekf_offset=[0,0],gps_offset=[0,0],ekf=base+'ekf',gps=base+'gps',
             joint=base+'joint',names=['right','left'],signs=[1,1],repos=[str(root)])
    cfg=folder/'smoke.yaml'
    cfg.write_text(yaml.safe_dump(c))
    rclpy.init(args=[])
    node=rclpy.create_node(name)
    ekf=node.create_publisher(Odometry,c['ekf'],10)
    gps=node.create_publisher(Odometry,c['gps'],10)
    joint=node.create_publisher(JointState,c['joint'],10)
    if orange:
        raw=node.create_publisher(String,c['gps_raw'],10)
        up={k:node.create_publisher(Imu if k=='imu' else Odometry,v,10)
            for k,v in c['upstream'].items()}
    proc=subprocess.Popen(['ros2','run','path_ladrc','trial','--ros-args',
                           '-p','config:='+str(cfg),'-r','__ns:=/'+name])
    try:
        start=time.monotonic()
        nxt=0.
        while proc.poll() is None:
            t=time.monotonic()-start
            if t>25:
                raise TimeoutError('trial did not finish')
            stamp=node.get_clock().now().to_msg()
            m=JointState()
            m.header.stamp=stamp
            m.name=['left','right']
            v=.01*(1-math.cos(t))
            m.velocity=[v/.064,v/.064]
            joint.publish(m)
            if t>=nxt:
                pos=Odometry()
                pos.header.stamp=stamp
                pos.header.frame_id=name
                pos.pose.pose.orientation.w=1.
                pos.pose.pose.position.x=.01*(t-math.sin(t))
                ekf.publish(pos)
                gps.publish(pos)
                if orange:
                    raw.publish(String(data='HDT: $GNHDT,90,T GGA: $GNGGA,000000,0,N,0,E,4,18,0.9,0,M'))
                    imu=Imu()
                    imu.header=pos.header
                    imu.orientation.w=1.
                    for k,pub in up.items():
                        pub.publish(imu if k=='imu' else pos)
                nxt=t+.1
            rclpy.spin_once(node,timeout_sec=.004)
        if proc.returncode:
            raise RuntimeError('ROS trial failed')
        d=next(folder.rglob('status.json')).parent
        assert json.loads((d/'status.json').read_text())['complete']
        with (d/'samples.csv').open() as f:
            rows=list(csv.DictReader(f))
        if orange:
            assert all((d/(k+'.csv')).is_file() for k in (*up,'gga'))
            assert all(r['gga_fix']=='4' and r['satellites']=='18' for r in rows)
        assert all(math.isnan(float(r['appliedR'])) and math.isnan(float(r['appliedL'])) for r in rows)
        assert any(float(r['x'])>float(r['ekf_x'])+.0001 for r in rows)
        subprocess.run(['ros2','run','path_ladrc','replay',str(d)],check=True)
        subprocess.run([sys.executable,str(root/'timing.py'),str(d)],check=True)
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
