"""Causal, offline replay of a stationary outdoor diagnostic. No ROS."""
import argparse
import csv
import json
import math
from pathlib import Path
import yaml
from path_ladrc.core import Route,local,Observer,command
from path_ladrc.predict import WheelBridge
from path_ladrc.session import Trial
from path_ladrc.storage import Log
from wheel_odom import Axle


def read(folder,key):
    with (folder/(key+'.csv')).open() as f:
        rows=list(csv.DictReader(f))
    prev=rx=0
    for row in rows:
        s,r=int(row['stamp_ns']),int(row['rx_ns'])
        if not prev<s<=r or r<rx:
            raise ValueError(key+' clock')
        prev,rx=s,r
    return rows


def run(folder,root,trial):
    meta=json.loads((folder/'meta.json').read_text())['cfg']
    status=json.loads((folder/'status.json').read_text())
    if not status['complete'] or status.get('log_error') or meta['mode']!='static':
        raise ValueError('need complete static recording')
    here=Path(__file__).resolve().parent
    c=yaml.safe_load((here/'config/trial.yaml').read_text())
    c.update(site='offline_static',mode='shadow',side=1.,vmax=.2,wmax=.2,
             root=str(root),trial=trial,source=str(folder.resolve()),repos=[str(here)],
             origin_policy='first usable EKF, no offset correction, diagnostic only')
    streams={k:read(folder,k) for k in ('joint','ekf','gps','odom')}
    end=min(int(a[-1]['rx_ns']) for a in streams.values())
    now=max(int(a[0]['rx_ns']) for a in streams.values())
    bridge=WheelBridge(c['ages'])
    axle=Axle()
    ptr=dict.fromkeys(streams,0)
    route=Route('straight',.2,.2,1.)
    ctl=Trial(route,c)
    def advance():
        nonlocal q,od
        for k,a in streams.items():
            while ptr[k]<len(a) and int(a[ptr[k]]['rx_ns'])<=now:
                r=a[ptr[k]]
                ptr[k]+=1
                stamps[k]=int(r['stamp_ns'])
                if k=='joint':
                    q=float(r['qR']),float(r['qL'])
                    bridge.push(stamps[k],q)
                    od=axle.update(stamps[k],float(r['posR']),float(r['posL']))
                elif k in ('ekf','odom'):
                    poses[k]=tuple(float(r[f]) for f in ('x','y','yaw_rad'))
    q=od=None
    poses,stamps={},{}
    while now<=end:
        advance()
        if bridge.ready(stamps['ekf']):
            break
        now+=5000000
    if now+14375000000>end:
        raise ValueError('insufficient shared data')
    c['origin']=list(poses['ekf'])
    c['start_rx_ns']=now
    base=poses['odom']
    initial=od[:3]
    log=Log(c,route.T,offline=True)
    peak=diff=hold_peak=0.
    clipped=0
    print('OFFLINE ONLY',log.dir,flush=True)
    try:
        for i in range(route.steps+1001):
            advance()
            raw=local(poses['ekf'],c['origin'],(0,0))
            pose,new=bridge.at(now,stamps['ekf'],raw)
            ages=[(now-stamps[k])*1e-9 for k in ('ekf','gps','joint')]
            if i==0:
                hold=Observer(pose)
            else:
                hold.advance(pose,(0.,0.),.005)
            noise=command(hold.z,pose[2],route.at(0.))
            hold_peak=max(hold_peak,abs(noise[0]),abs(noise[1]))
            row=ctl.step(i*.005,pose,q,ages)
            x,y,h=local(od[:3],initial,(0,0))
            X,Y,H=local(poses['odom'],base,(0,0))
            row.update(hold_zero_input_R=noise[0],hold_zero_input_L=noise[1],rx_grid_ns=now,ekf_new=int(new),ekf_age=ages[0],gps_age=ages[1],
                       joint_age=ages[2],wheel_x=x,wheel_y=y,wheel_yaw=h,
                       odom_x=X,odom_y=Y,odom_yaw=H)
            log.put('samples',row)
            peak=max(peak,abs(row['rawR']),abs(row['rawL']))
            clipped+=any(abs(row['raw'+k]-row['limited'+k])>1e-10 for k in 'RL')
            diff=max(diff,math.hypot(x-X,y-Y))
            now+=5000000
    finally:
        ctl.stop('interrupted')
        log.close(ctl.reason)
    print(ctl.reason,'ticks',i+1,'peak hypothetical raw A',peak,
          'limited ticks',clipped,'peak latest odom difference m',diff)
    print("static target, assumed zero ESO input, peak raw A",hold_peak)
    return log.dir


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    p.add_argument('--root',default='~/ladrc_trials')
    p.add_argument('--trial',type=int,default=1)
    a=p.parse_args()
    run(a.folder,a.root,a.trial)
