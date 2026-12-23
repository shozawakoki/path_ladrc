"""One shot controller. Device adapter deliberately absent."""
import math
from .core import Observer, command, point, limit, velocity, H


class Trial:
    def __init__(self, route, cfg, driver=None):
        self.route, self.cfg, self.driver = route,cfg,driver
        self.mode = cfg['mode']
        self.reason = ''
        self.last = None
        self.u = (0.,0.)
        if self.mode not in ('manual','shadow','auto'):
            raise ValueError('disabled')
        if (self.mode=='auto') != (driver is not None):
            raise ValueError('exclusive backend required')
        if driver is not None:
            if cfg.get('permit') is not True or not driver.ready():
                raise PermissionError('not armed')
            if len(cfg['ages'])!=3 or not all(math.isfinite(cfg[k]) and cfg[k]>0
                    for k in ('trip_a','slew','overspeed_rad_s','jump_m','jump_rad','max_dt','min_dt')):
                raise ValueError('protections')
            if not 0 < cfg['cap'] <= min(8,driver.continuous_a):
                raise ValueError('continuous limit')

    def stop(self, reason):
        if not self.reason:
            self.reason = reason
            if self.driver is not None:
                self.driver.safe_stop(reason)  # must latch independently

    def step(self, t, pose, q, age, feedback=(math.nan,math.nan)):
        if self.reason:
            raise RuntimeError('latched')
        try:
            return self._step(t,pose,q,age,feedback)
        except Exception as exc:
            self.stop(str(exc) or type(exc).__name__)
            raise

    def _step(self,t,pose,q,age,feedback):
        c = self.cfg
        dt = 0. if self.last is None else t-self.last
        if not all(map(math.isfinite,(t,*pose,*q,*age))):
            raise ValueError('nonfinite')
        if self.last is None:
            if t!=0:
                raise ValueError('start')
        elif not c['min_dt'] <= dt <= c['max_dt'] or dt<=0:
            raise ValueError('period')
        if any(not math.isfinite(b) or a<0 or a>b for a,b in zip(age,c['ages'])) or len(age)!=len(c['ages']):
            raise ValueError('stale')
        if self.last is not None:
            x,y,h=self.pose
            if (math.hypot(x-pose[0],y-pose[1])>c['jump_m'] or
                abs(math.remainder(h-pose[2],2*math.pi))>c['jump_rad']):
                raise ValueError('pose jump')
        self.pose,self.last=pose,t
        v,w=velocity(*q)
        row=dict(t=t,dt=dt,x=pose[0],y=pose[1],theta=pose[2],v=v,omega=w,
                 qR=q[0],qL=q[1],measR=feedback[0],measL=feedback[1],mode=self.mode)
        if self.mode=='manual':
            return row
        if max(map(abs,q))>=c['overspeed_rad_s']:
            raise ValueError('overspeed')
        driver=self.driver
        if driver is not None:
            if not driver.ready() or not all(math.isfinite(i) and abs(i)<c['trip_a'] for i in feedback):
                raise ValueError('CAN/owner/estop/current')
        if not dt:
            if abs(v)>.02 or abs(w)>.05:
                raise ValueError('moving start')
            self.obs=Observer(pose)
        else:
            self.obs.advance(pose,self.u,dt)
        ref=self.route.at(t)
        z=self.obs.z
        raw=command(z,pose[2],ref)
        wanted=limit(raw,self.u,c['cap'],c['slew'],dt or H)
        prev=self.u
        end=t>=self.route.T+5-1e-10
        if end:
            self.stop('complete')
            self.u=(math.nan,math.nan)
        elif driver is None:
            self.u=wanted
        else:
            # Synchronous tick contract. No further rate/abs clipping unreported.
            self.u=tuple(driver.commit(wanted,t))
            if len(self.u)!=2 or not all(math.isfinite(x) and abs(x)<=c['cap'] for x in self.u):
                raise ValueError('bad applied acknowledgement')
        row.update(ref._asdict())
        row.update(zip('z1x z1y z2x z2y z3x z3y'.split(),z))
        row.update(xp=point(pose)[0],yp=point(pose)[1],rawR=raw[0],rawL=raw[1],
                   prevR=prev[0],prevL=prev[1],limitedR=wanted[0],limitedL=wanted[1],
                   appliedR=self.u[0] if driver else math.nan,
                   appliedL=self.u[1] if driver else math.nan,reason=self.reason)
        return row
