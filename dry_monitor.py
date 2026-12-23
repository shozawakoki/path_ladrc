"""Companion for path_current_dry.launch.py ONLY. No command publishers."""
import argparse
import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
from path_ladrc.core import H, Route, Observer, command, limit, velocity, Target, point
from path_ladrc.storage import Log

NAMES=('right_wheel_joint','left_wheel_joint')
TOPIC='/path_dry/dynamic_joint_states'


def reference(direction,t):
    if direction==0:
        return Route('straight',.2,.4,.5).at(t)
    base=Route('square',.2,.4,.5)
    ref=base.at((base.line+min(t/H,base.turn))*H)
    return Target(0.,0.,direction*ref.theta_ref,0.,direction*ref.omega_ref,
                  ref.xp_ref-.5,direction*ref.yp_ref,ref.dxp_ref,direction*ref.dyp_ref,
                  ref.ddxp_ref,direction*ref.ddyp_ref)


def verify(source):
    with tempfile.TemporaryDirectory() as tmp:
        binary=str(Path(tmp)/'test')
        subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror',
                        '-I',str(source/'include'),str(source/'tests/test_path_dry.cpp'),
                        '-o',binary],check=True)
        lines=subprocess.check_output([binary,'csv'],text=True).splitlines()
        variable=subprocess.check_output([binary,'csv','jitter'],text=True).splitlines()
    totals={}
    for row in csv.reader(lines):
        d,t,x,y,h,ur,ul,rawr,rawl=map(float,row)
        if t==0:
            obs=Observer((x,y,h))
            expected=(0.,0.)
            totals[d]=[0,0.]
        else:
            obs.advance((x,y,h),(ur,ul),H)
        u=command(obs.z,h,reference(d,t))
        err=max(abs(u[0]-rawr),abs(u[1]-rawl),abs(ur-expected[0]),abs(ul-expected[1]))
        if not math.isfinite(err) or err>1.e-8:
            raise ValueError((d,t,err))
        totals[d][0]+=1
        totals[d][1]=max(totals[d][1],err)
        expected=limit(u,(ur,ul),.5,2.,H)
    expected_counts={0.:Route('straight',.2,.4,.5).steps+1000,
                     1.:Route('square',.2,.4,.5).turn+1000,
                     -1.:Route('square',.2,.4,.5).turn+1000}
    if {d:v[0] for d,v in totals.items()}!=expected_counts:
        raise ValueError('missing simulation rows')
    print('direction: [ticks, max abs raw and simulated applied residual A]',totals)

    traces={d:Trace() for d in totals}
    complete=set()
    worst=0.
    for values in csv.reader(variable):
        d,t,seq,phase,r,l,vr,vl,ur,ul,rr,rl=map(float,values)
        def entry(pos,vel,u,raw):
            return dict(dry_direction=d,dry_time=t,dry_ack=seq,dry_phase=phase,
                        position=pos,velocity=vel,sim_applied_a=u,sim_requested_a=raw)
        row=traces[d].read(entry(r,vr,ur,rr),entry(l,vl,ul,rl))
        if d in complete or row['missing']:
            raise ValueError('sequence error')
        if phase==2:
            complete.add(d)
        else:
            worst=max(worst,row['residual_A'])
    if complete!=set(totals):
        raise ValueError('incomplete variable-period test')
    print('variable periods 4.2-5.8 ms, max abs residual A',worst)


def decode(m):
    if len(m.joint_names)!=2 or len(m.interface_values)!=2 or set(m.joint_names)!=set(NAMES):
        raise ValueError('joint map')
    result=[]
    for name in NAMES:
        fields=m.interface_values[m.joint_names.index(name)]
        if len(fields.interface_names)!=len(fields.values):
            raise ValueError('field size')
        entry=dict(zip(fields.interface_names,fields.values))
        if len(entry)!=len(fields.values):
            raise ValueError("duplicate interface")
        for field in ('position','velocity','dry_ack','dry_phase','dry_direction',
                      'sim_requested_a','sim_applied_a','dry_time'):
            if field not in entry or not math.isfinite(entry[field]):
                raise ValueError(field)
        if abs(entry['sim_applied_a'])>.50000001:
            raise ValueError('simulated cap')
        result.append(entry)
    for f in ('dry_ack','dry_phase','dry_direction','dry_time'):
        if result[0][f]!=result[1][f]:
            raise ValueError('asymmetric '+f)
    return result


class Trace:
    def __init__(self):
        self.prev=(0.,0.)
        self.pose=(0.,0.,0.)
        self.seq=0
        self.missing=0
        self.direction=None
        self.elapsed=0.
        self.obs=Observer(self.pose)
        self.applied=(0.,0.)
        self.last_dt=H

    def read(self,right,left):
        phase=right['dry_phase']
        if phase==0:
            if self.seq:
                raise ValueError("unexpected restart")
            return None
        if phase not in (1,2):
            raise ValueError('simulation stopped with fault')
        seq=int(right['dry_ack'])
        direction=right['dry_direction']
        if self.direction is None:
            self.direction=direction
        elapsed=right['dry_time']
        if (seq!=right['dry_ack'] or seq<1 or seq<self.seq or elapsed<self.elapsed or
                direction!=self.direction or direction not in (0,1,-1)):
            raise ValueError('bad state')
        if phase==1 and (seq==self.seq or elapsed==self.elapsed):
            raise ValueError('duplicate cycle')
        if phase==2:
            if right['sim_applied_a'] or left['sim_applied_a']:
                raise ValueError('terminal current')
            if elapsed+1e-10 < (4.690 if direction==0 else 7.365)+5:
                raise ValueError('early termination')
        dt=elapsed-self.elapsed
        self.missing+=max(0,seq-self.seq-int(phase==1))
        self.seq=seq
        self.elapsed=elapsed
        pos=(right['position'],left['position'])
        ds,dh=velocity(pos[0]-self.prev[0],pos[1]-self.prev[1])
        x,y,h=self.pose
        self.pose=x+ds*math.cos(h+dh/2),y+ds*math.sin(h+dh/2),h+dh
        self.prev=pos
        v,w=velocity(right['velocity'],left['velocity'])
        extra={}
        if phase==1 and not self.missing:
            # raw and applied on this row belong to [elapsed-dt,elapsed).
            ref=reference(direction,elapsed-dt)
            raw=command(self.obs.z,self.obs.pose[2],ref)
            exp=limit(raw,self.applied,.5,2.,self.last_dt)
            self.applied=(right['sim_applied_a'],left['sim_applied_a'])
            residual=max(abs(a-b) for a,b in zip((*raw,*exp),
                (right['sim_requested_a'],left['sim_requested_a'],*self.applied)))
            if not math.isfinite(residual) or residual>1e-7:
                raise ValueError('C++/Python current mismatch')
            self.obs.advance(self.pose,self.applied,dt)
            self.last_dt=dt
            extra=dict(residual_A=residual,**ref._asdict(),
                       **dict(zip(('z1x','z1y','z2x','z2y','z3x','z3y'),self.obs.z)))
        columns=['residual_A',*Target._fields,'z1x','z1y','z2x','z2y','z3x','z3y']
        px,py=point(self.pose)
        return dict(t=elapsed,dt=dt,seq=seq,phase=int(phase),direction=int(direction),
                    px=px,py=py,**{k:extra.get(k,'') for k in columns},
                    x=self.pose[0],y=self.pose[1],yaw=self.pose[2],v=v,omega=w,
                    qR=right['velocity'],qL=left['velocity'],
                    rawR=right['sim_requested_a'] if phase==1 else '',
                    rawL=left['sim_requested_a'] if phase==1 else '',
                    simR=right['sim_applied_a'],simL=left['sim_applied_a'],
                    missing=self.missing)


def launch_simulation(src, directory, route):
    from ament_index_python.packages import get_package_share_directory
    share=Path(get_package_share_directory('zlac_can_bringup'))
    # Only use the reviewed mock launch, configuration and URDF in this workspace.
    for name in ('launch/path_current_dry.launch.py','config/path_current_dry.yaml',
                 'urdf/path_current_dry.urdf'):
        if (share/name).read_bytes()!=(src/'zlac8015d_can_bringup'/name).read_bytes():
            raise RuntimeError('simulation overlay mismatch')
    return subprocess.Popen(['ros2','launch','zlac_can_bringup','path_current_dry.launch.py',
                             'route:='+route],start_new_session=True,
                            env=dict(os.environ,PATH_DRY_CAPTURE_DIR=str(directory.resolve()/'controller')))


def stop_simulation(child):
    if child is None or child.poll() is not None:
        return
    try:
        os.killpg(child.pid,signal.SIGINT)
        child.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid,signal.SIGTERM)
        child.wait(timeout=5)
    except ProcessLookupError:
        pass


def monitor(root,trial,route=None):
    if os.getenv('ROS_LOCALHOST_ONLY')!='1' or os.getenv('ROS_DOMAIN_ID')!='91':
        raise SystemExit('Use unused localhost domain 91 only')
    import rclpy
    from control_msgs.msg import DynamicJointState
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    rclpy.init(args=[])
    node=Node('path_dry_observer')
    pub=node.create_publisher(Odometry,'/path_dry/odom',10)
    trace=Trace()
    src=Path(__file__).resolve().parents[1]
    cfg=dict(root=root,mode='dry',site='synthetic',shape='current',condition='bench',
             synthetic=True,trial=trial,cap_sim_A=.5,slew_sim_A_s=2.,nominal_H=H,
             repos=[str(src/name) for name in
                    ('path_ladrc','zlac8015d_hardware','zlac8015d_can_bringup')])
    cfg.update(capture_route=route, subscriber_depth=256)
    child=None
    log=Log(cfg,None)
    reason='interrupted'
    finished=False
    print('Waiting for simulation:',log.dir,flush=True)

    def receive(msg):
        nonlocal finished
        row=trace.read(*decode(msg))
        if row is None:
            return
        m=Odometry()
        m.header.stamp=msg.header.stamp
        m.header.frame_id='path_dry_odom'
        m.child_frame_id='path_dry_base'
        m.pose.pose.position.x=row['x']
        m.pose.pose.position.y=row['y']
        m.pose.pose.orientation.z=math.sin(row['yaw']/2)
        m.pose.pose.orientation.w=math.cos(row['yaw']/2)
        m.twist.twist.linear.x=row['v']
        m.twist.twist.angular.z=row['omega']
        pub.publish(m)
        log.put('dry',dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,**row))
        finished=row['phase']==2

    try:
        qos=QoSProfile(depth=256,reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(DynamicJointState,TOPIC,receive,qos)
        if route:
            if node.count_publishers(TOPIC):
                raise RuntimeError('stop previous simulation first')
            child=launch_simulation(src,log.dir,route)
        end=time.monotonic()+90
        while rclpy.ok() and not finished:
            rclpy.spin_once(node,timeout_sec=.1)
            if child and child.poll() is not None and not finished:
                raise RuntimeError('simulation exited before terminal state')
            if time.monotonic()>end or node.count_publishers(TOPIC)>1:
                raise RuntimeError('timeout or multiple publishers')
        if finished:
            reason='complete' if not trace.missing else 'incomplete_telemetry'
            print(reason,'sequence',trace.seq,'missing',trace.missing,'pose',trace.pose)
            if route:
                deadline=time.monotonic()+5
                while not (log.dir/'controller'/'cycles.csv').is_file():
                    if time.monotonic()>=deadline:
                        raise RuntimeError('missing C++ capture, check hardware build')
                    time.sleep(.025)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        reason=str(e) or type(e).__name__
        raise
    finally:
        try:
            stop_simulation(child)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            log.close(reason)
    if reason in ('complete','incomplete_telemetry') and (route or trace.missing):
        from dry_diagnose import report as diagnose
        diagnose(log.dir)
    if reason=='incomplete_telemetry':
        raise SystemExit(2)
    if reason=='complete':
        # File I/O and analysis only after the ROS observer and writer have stopped.
        from dry_report import report
        report(log.dir,quiet=bool(route))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--verify',type=Path,help='offline C++/Python test, hardware source directory')
    p.add_argument('--root',default='~/ladrc_trials')
    p.add_argument('--trial',type=int,default=1)
    p.add_argument('--capture',choices=['straight','left','right'],
                   help='launch the isolated simulation and capture every C++ read in one terminal')
    args=p.parse_args()
    if args.trial<1:
        p.error('positive trial number required')
    if args.verify:
        verify(args.verify)
    else:
        monitor(args.root,args.trial,args.capture)
