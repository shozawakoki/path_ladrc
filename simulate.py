"""Offline-only plant and marker fixtures. No ROS imports or device access."""
import argparse
from pathlib import Path
import yaml
from math import cos,sin
from path_ladrc.core import Route,velocity,H,B,L,R
from path_ladrc.session import Trial
from path_ladrc.storage import Log
from path_ladrc.predict import WheelBridge


class MemoryDrive:
    continuous_a=8.

    def __init__(self):
        self.stopped=False
        self.u=(0.,0.)

    def ready(self):
        return not self.stopped

    def commit(self,wanted,t):
        if self.stopped:
            raise RuntimeError('latched')
        self.u=wanted
        return self.u

    def safe_stop(self,reason):
        self.stopped=True
        self.u=(0.,0.)


def run(shape,root,mode,num,ideal,stride,hold=False,short=False):
    c=yaml.safe_load((Path(__file__).parent/'config/trial.yaml').read_text())
    c.update(site='synthetic',trial=num,shape=shape,mode=mode,root=root,synthetic=True,
             permit=mode=='auto',vmax=1.,wmax=1.,cap=8.,slew=1000.,trip_a=9.,
             frame='simulation',origin=[0.,0.,0.],ekf_offset=[0.,0.],gps_offset=[0.,0.],
             ideal=ideal,stride=stride,hold=hold)
    if short:
        if shape!='straight' or mode!='auto' or ideal:
            raise ValueError('short profile requires closed-loop straight simulation')
        c.update(side=1.,vmax=.2,wmax=.2,cap=.5,slew=2.,site='synthetic_short')
    bridge=WheelBridge(c["ages"])
    route=Route(shape,c['vmax'],c['wmax'],c['side'])
    drive=MemoryDrive()
    ctl=Trial(route,c,drive if mode=='auto' else None)
    log=Log(c,route.T,offline=True)
    pose=(0.,0.,0.)
    q=(0.,0.)
    error=0.
    try:
        for i in range(route.steps+1001):
            t=i*H
            ref=route.at(t)
            if ideal or mode=='manual':
                pose=ref[:3]
                q=((ref.v_ref+L*ref.omega_ref/2)/R,(ref.v_ref-L*ref.omega_ref/2)/R)
            ns=1700000000000000000+i*5000000
            def event(j):
                return dict(stamp_ns=ns,recv_ns=ns,mono_ns=ns,latency=0.,gap=j*H)
            if i%stride==0:
                seen=pose
                fix=ns
                for k in ['ekf','gps']:
                    log.put(k,dict(**event(stride),x=pose[0],y=pose[1],theta=pose[2]))
            log.put('joint',dict(**event(1),right=q[0],left=q[1]))
            bridge.push(ns,q)
            predicted,new=bridge.at(ns,fix,seen)
            used=seen if hold or mode=='manual' else predicted
            row=ctl.step(t,used,q,[(i%stride)*H]*2+[0.],drive.u)
            log.put('samples',dict(**row,ros_ns=ns,mono_ns=ns,ekf_stamp=fix,
                                   ekf_x=seen[0],ekf_y=seen[1],ekf_theta=seen[2],
                                   ekf_new=int(new),ekf_age=(ns-fix)*1e-9))
            error=max(error,((pose[0]-ref.x_ref)**2+(pose[1]-ref.y_ref)**2)**.5)
            nxt=tuple(w+H*B*u for w,u in zip(q,drive.u))
            v,w=velocity(*[(a+b)/2 for a,b in zip(q,nxt)])
            x,y,h=pose
            pose=(x+v*H*cos(h+w*H/2),y+v*H*sin(h+w*H/2),h+H*w)
            q=nxt
        ctl.stop('complete')
    finally:
        ctl.stop('interrupted')
        log.close(ctl.reason)
        print(log.dir,ctl.reason,'peak center error [m]',error)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('root')
    parser.add_argument('--fixtures',action='store_true')
    parser.add_argument('--stride',type=int,choices=range(1,41),default=1)
    parser.add_argument("--hold",action="store_true")
    parser.add_argument('--short',action='store_true',help='1 m, 0.2 m/s, 10 Hz poses, simulated current only')
    args=parser.parse_args()
    if args.short:
        if args.hold or args.fixtures or args.stride not in (1,20):
            parser.error('short uses a fixed 10 Hz pose profile')
        run('straight',args.root,'auto',1,False,20,short=True)
        raise SystemExit(0)
    for name in ['straight','square','circle']:
        if args.fixtures:
            for n in [1,2]:
                run(name,args.root,'manual',n,True,1)
        run(name,args.root,'auto',1,args.fixtures,args.stride,args.hold)
