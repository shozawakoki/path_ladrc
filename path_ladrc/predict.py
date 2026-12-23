"""Causal wheel propagation between absolute EKF fixes. All stamps in ns."""
from collections import deque
from math import cos, sin, remainder, isfinite
from .core import velocity, TAU


class WheelBridge:
    def __init__(self, ages):
        self.pose_limit = round(ages[0]*1e9)
        self.wheel_limit = round(ages[2]*1e9)
        if min(self.pose_limit, self.wheel_limit) <= 0:
            raise ValueError('invalid measurement age')
        self.history = deque(maxlen=4096)
        self.last_fix = self.last_tick = None

    def push(self, stamp, q):
        h = self.history
        if len(q)!=2 or not all(map(isfinite,q)) or (h and stamp<=h[-1][0]):
            raise ValueError('encoder value/time')
        h.append((stamp,*velocity(*q)))
        while len(h)>1 and h[1][0]<stamp-self.pose_limit:
            h.popleft()

    def ready(self, stamp):
        return bool(self.history) and self.history[0][0]<=stamp

    def at(self, now, fix, pose):
        if not self.ready(fix) or not 0<=now-fix<=self.pose_limit:
            raise ValueError('EKF age/history')
        if self.last_tick is not None and (now<=self.last_tick or fix<self.last_fix):
            raise ValueError('nonmonotone clock')
        if not 0<=now-self.history[-1][0]<=self.wheel_limit:
            raise ValueError('wheel age')
        if not all(map(isfinite,pose)):
            raise ValueError('EKF value')
        x,y,h=pose
        def move(v,w,dt):
            nonlocal x,y,h
            mid=h+w*dt/2
            x+=v*dt*cos(mid)
            y+=v*dt*sin(mid)
            h+=w*dt
        it=iter(self.history)
        t,v,w=next(it)
        for end,b,c in it:
            if end>fix:
                if end-t>self.wheel_limit:
                    raise ValueError('wheel gap')
                # Mean of linearly interpolated endpoint velocities on the overlap.
                start=max(t,fix)
                f=.5*(end-start)/(end-t)
                move(b+f*(v-b),c+f*(w-c),(end-start)*1e-9)
            t,v,w=end,b,c
        move(v,w,(now-max(fix,t))*1e-9)
        new=fix!=self.last_fix
        self.last_tick,self.last_fix=now,fix
        return (x,y,remainder(h,TAU)), new
