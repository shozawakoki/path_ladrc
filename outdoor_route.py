"""Outdoor straight or square. No hardware access unless --shadow or --arm."""
import argparse
import time
import json
import math
import signal
from pathlib import Path

from antenna import OFFSET

VMAX = 1.0
WMAX = 0.2
V_STOP = 1.20
from indoor_line import Line
from path_ladrc.core import H, B, Observer, Route, command, local, point, velocity
from path_ladrc.storage import Log


def arguments(argv=None):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument('--route', required=True, choices=['straight','square'])
    p.add_argument('--condition', choices=['flat','loaded','grass'], default='flat')
    p.add_argument('--site', default='courtyard')
    p.add_argument('--trial', type=int, required=True)
    p.add_argument('--side', type=float, choices=[.3,1.,10.], default=10.)
    p.add_argument('--root', default='~/ladrc_trials')
    p.add_argument('--ekf-offset', type=float, nargs=2, metavar=('FORWARD','LEFT'))
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--arm', action='store_true')
    mode.add_argument('--shadow', action='store_true')
    a = p.parse_args(argv)
    if a.trial<1 or not a.site.replace('_','').isalnum():
        p.error('invalid site or trial')
    if a.arm and a.ekf_offset is None:
        p.error('specify verified EKF point relative to axle in m with --ekf-offset')
    if a.ekf_offset and not all(map(math.isfinite,a.ekf_offset)):
        p.error('invalid offset')
    if a.ekf_offset and any(a.ekf_offset):
        p.error('courtyard EKF already receives axle positions; use --ekf-offset 0 0')
    if not (a.arm or a.shadow) and a.ekf_offset:
        p.error('simulated observations are at the axle')
    return a


def anchor(pose,offset):
    x,y,h=pose
    dx,dy=offset
    return x-dx*math.cos(h)+dy*math.sin(h),y-dx*math.sin(h)-dy*math.cos(h),h


class Control:
    def __init__(self,route,shadow=False):
        self.route=route
        self.shadow=shadow
        self.driver=Line(direct_8a=True)
        self.prev=(0.,0.)
        self.last=None
        self.saturated=0.
        self.row=None

    def step(self,t,pose,q):
        if not all(map(math.isfinite,(t,*pose,*q))):
            raise ValueError('nonfinite input')
        x,y,h=pose
        if self.last is None:
            if t!=0: raise ValueError('start')
            self.obs=Observer(pose)
            dt=0.
        else:
            dt=t-self.last
            if not 0<dt<=.020: raise ValueError('cycle gap')
            X,Y,A=self.obs.pose
            if math.hypot(x-X,y-Y)>.025 or abs(math.remainder(h-A,math.tau))>.05:
                raise ValueError('pose jump')
            self.obs.advance(pose,self.prev,dt)
        self.last=t
        ref=self.route.at(t)
        raw=command(self.obs.z,h,ref)
        codes=self.driver.quantize(raw,dt)
        v,w=velocity(*q)
        xp,yp=point(pose)
        ex,ey,eh=local(pose,ref[:3],(0,0))
        self.saturated=self.saturated+dt if max(map(abs,raw))>=8 else 0.
        self.row=dict(t=t,dt=dt,**ref._asdict(),x=x,y=y,theta=h,v=v,omega=w,
                      xp=xp,yp=yp,along_m=ex,cross_m=ey,yaw_error_rad=eh,
                      **dict(zip('z1x z1y z2x z2y z3x z3y'.split(),self.obs.z)),
                      qR=q[0],qL=q[1],prev_R_A=self.prev[0],prev_L_A=self.prev[1],
                      raw_R_A=raw[0],raw_L_A=raw[1],
                      limited_R_A=codes[0]/1000,limited_L_A=codes[1]/1000)
        if not self.shadow:
            if abs(eh)>.15 or abs(ey)>.04 or abs(ex)>.06:
                raise RuntimeError('tracking deviation')
            if abs(v)>V_STOP or abs(w)>.5 or v<-.04:
                raise RuntimeError('unexpected velocity')
            if self.saturated>.25: raise RuntimeError('sustained saturation')
        return codes

    def commit(self,codes):
        if not self.shadow:
            self.prev=tuple(i/1000 for i in codes)


def simulate(ctrl,log):
    x=y=h=0.
    q=(0.,0.)
    for k in range(ctrl.route.steps+1001):
        while log.q.qsize()>4096 and not log.err: time.sleep(.005)
        ns=k*5000000
        if k%20==0:
            log.put('ekf',dict(stamp_ns=ns,x=x,y=y,theta=h))
        log.put('joint',dict(stamp_ns=ns,right=q[0],left=q[1]))
        codes=ctrl.step(k*H,(x,y,h),q)
        log.put('samples',dict(**ctrl.row,ros_ns=ns,sent=0,meas_R_A=None,meas_L_A=None))
        ctrl.commit(codes)
        nxt=tuple(v+H*B*u for v,u in zip(q,ctrl.prev))
        v,w=velocity(*[(a+b)/2 for a,b in zip(q,nxt)])
        x+=H*v*math.cos(h+H*w/2)
        y+=H*v*math.sin(h+H*w/2)
        h+=H*w
        q=nxt


def run(a):
    sim=not (a.arm or a.shadow)
    base=Path(__file__).resolve().parent
    route=Route(a.route,VMAX,WMAX,a.side)
    cfg=dict(root=a.root,site=('synthetic_' if sim else 'outdoor_')+a.site,
             mode='shadow' if a.shadow else 'auto',synthetic=sim,shape=a.route,
             condition=a.condition,trial=a.trial,side=a.side,vmax=VMAX,wmax=WMAX,
             origin=[0,0,0] if sim else None,ekf_offset=a.ekf_offset or [0,0],
             ages=[.30,.50,.030],cap_A=8,slew=None,hold=5,period=H,
             repos=[str(base),'~/ros2_ws/src/orange2026B','~/ros2_ws/src/cxd5602pwbimu',
                    '~/ros2_ws/src/UM982-RTK-GPS-Library'])
    if not sim:
        cfg.update(gnss_antenna_offset_m=OFFSET,gps_offset=[0,0],correction='before_fusion')
    print('SIMULATION' if sim else ('NO CAN TX' if a.shadow else 'LIVE'),
          a.route,a.side,'m, T =',route.T,'s + 5 s',flush=True)
    if a.arm:
        token=f'{a.route.upper()}-{a.side:g}M-8A'
        if input('Sole CAN writer, verified EKF scale/axes/offset, clear route, stop operator ready? Type '+token+': ')!=token:
            raise SystemExit('cancelled')
    ctrl=Control(route,a.shadow)
    log=Log(cfg,route.T)
    print(log.dir,flush=True)
    info=dict(result='ABORTED',mode='simulation' if sim else cfg['mode'])
    reason='interrupted'
    try:
        if sim:
            simulate(ctrl,log)
        else:
            from outdoor_live import live
            live(ctrl,log,cfg,info)
        reason='complete'
        info['result']='COMPLETE'
    except BaseException as exc:
        reason=repr(exc)
        raise
    finally:
        info.update(reason=reason,last_computed=ctrl.row)
        try:
            log.close(reason if sim or reason!='complete' else 'finalizing')
            if not sim:
                from outdoor_live import convert_ekf
                convert_ekf(log.dir,cfg)
                if reason=='complete':
                    (log.dir/'status.json').write_text(json.dumps(dict(complete=True,reason=reason,log_error='')))
        except Exception as err:
            info.update(result='LOG_ERROR',log_error=repr(err))
            raise
        finally:
            if log.err:
                info.update(result='LOG_ERROR',log_error=str(log.err))
            (log.dir/'summary.json').write_text(json.dumps(info,indent=2))
            print(info['result'],reason,info.get('stop',{}),flush=True)
            if not log.err:
                try:
                    from field_checks import check
                    result=check(log.dir)
                    print('Checks:',log.dir/'checks.json','ticks',result['ticks'],
                          'sent',result['sent_ticks'],'Hz',result.get('control_Hz'),
                          'yaw peak [deg]',result['peaks'].get('yaw_deg'))
                except Exception as err:
                    print('Postprocessing failed; raw data retained:',repr(err))
    return log.dir


if __name__=='__main__':
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt)
    run(arguments())
