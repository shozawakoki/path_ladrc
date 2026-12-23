"""SI units. Tuples ordered R,L. No ROS, device or clock dependency."""
from math import ceil, pi, sin, cos, hypot, isfinite, remainder
from typing import NamedTuple

H, R, L, A, B = .005, .064, .354, .177, 18.
TAU = 2*pi


class Target(NamedTuple):
    x_ref: float
    y_ref: float
    theta_ref: float
    v_ref: float
    omega_ref: float
    xp_ref: float
    yp_ref: float
    dxp_ref: float
    dyp_ref: float
    ddxp_ref: float
    ddyp_ref: float


class Route:
    def __init__(self, shape, vmax=1., wmax=1., side=10.):
        if not (0 < vmax <= 1 and 0 < wmax <= 1 and 0 < side <= 10):
            raise ValueError('route limits')
        self.shape, self.side = shape, side
        def ticks(d, v):
            return ceil(1.875*d/v/H - 1e-10)
        self.line = ticks(side, vmax)
        self.turn = ticks(pi/2, wmax)
        self.steps = dict(straight=self.line, square=4*(self.line+self.turn),
                          circle=ticks(TAU, min(wmax, vmax/5)))[shape]
        self.T = self.steps*H

    def at(self, t):
        k = max(0., min(self.steps, t/H))
        circle = self.shape == 'circle'
        turn = False
        i = 0
        if self.shape == 'square':
            pair = self.line+self.turn
            i = min(3, int(k//pair))
            k -= i*pair
            if k >= self.line:
                turn = True
                k -= self.line
        N = self.steps if circle else (self.turn if turn else self.line)
        d = TAU if circle else (pi/2 if turn else self.side)
        u = k/N
        s = d*u**3*(10+u*(6*u-15))
        ds = d*30*u*u*(1-u)**2/(N*H)
        dd = d*60*u*(1-u)*(1-2*u)/(N*H)**2
        th = i*pi/2
        v = w = dv = dw = 0.
        if circle:
            th, w, dw = s, ds, dd
            x, y = 5*sin(th), 5*(1-cos(th))
            if k == N:
                x = y = 0.
            v, dv = 5*w, 5*dw
        else:
            b = self.side
            x, y = [(0,0),(b,0),(b,b),(0,b),(0,0)][i+int(turn)]
            if turn:
                th += s
                w, dw = ds, dd
            else:
                x += s*cos(th)
                y += s*sin(th)
                v, dv = ds, dd
        c, h = cos(th), sin(th)
        f, g = dv-A*w*w, v*w+A*dw
        return Target(x,y,th,v,w,x+A*c,y+A*h,v*c-A*w*h,v*h+A*w*c,
                      f*c-g*h,f*h+g*c)


def local(pose, origin, offset):
    x,y,h = pose
    X,Y,o = origin
    a,b = offset
    x -= X+a*cos(h)-b*sin(h)
    y -= Y+a*sin(h)+b*cos(h)
    return (x*cos(o)+y*sin(o), y*cos(o)-x*sin(o), remainder(h-o, TAU))


def velocity(right, left):
    return R*(right+left)/2, R*(right-left)/L


def point(pose):
    x,y,h = pose
    return x+A*cos(h), y+A*sin(h)


def command(z, h, ref):
    x,y,v,w,f,g = z
    a = ref.ddxp_ref+9*(ref.xp_ref-x)+6*(ref.dxp_ref-v)-f
    b = ref.ddyp_ref+9*(ref.yp_ref-y)+6*(ref.dyp_ref-w)-g
    m = a*cos(h)+b*sin(h)
    n = L/(2*A)*(b*cos(h)-a*sin(h))
    return (m+n)/(R*B), (m-n)/(R*B)


def derivative(z, pose, applied):
    x,y,v,w,f,g = z
    px,py = point(pose)
    dx,dy = px-x,py-y
    m,n = velocity(*applied)
    c,s = cos(pose[2]), sin(pose[2])
    return (v+72*dx,w+72*dy,f+B*(m*c-A*n*s)+1728*dx,
            g+B*(m*s+A*n*c)+1728*dy,13824*dx,13824*dy)


def add(z,k,d):
    return tuple(a+b*d for a,b in zip(z,k))


class Observer:
    def __init__(self, pose):
        self.pose = pose
        self.z = (*point(pose),0.,0.,0.,0.)

    def advance(self, pose, applied, dt):
        if not (0 < dt <= .025 and all(map(isfinite, (*pose,*applied)))):
            raise ValueError('invalid integration interval/input')
        x,y,h = self.pose
        mid = ((x+pose[0])/2,(y+pose[1])/2,h+remainder(pose[2]-h,TAU)/2)
        z = self.z
        k = derivative(z,self.pose,applied)
        l = derivative(add(z,k,dt/2),mid,applied)
        m = derivative(add(z,l,dt/2),mid,applied)
        n = derivative(add(z,m,dt),pose,applied)
        self.z = add(z, (a+2*b+2*c+d for a,b,c,d in zip(k,l,m,n)),dt/6)
        self.pose = pose
        return self.z


def limit(raw, prev, cap, slew, dt):
    if not (0 < cap <= 8 and slew > 0 and dt > 0 and
            all(map(isfinite, (*raw,*prev,cap,slew,dt)))):
        raise ValueError('invalid current or limits')
    return tuple(max(-cap,min(cap,max(p-slew*dt,min(p+slew*dt,u))))
                 for u,p in zip(raw,prev))


def wheels(msg, names, signs, attr='velocity'):
    if len(names)!=2 or names[0]==names[1] or any(msg.name.count(n)!=1 for n in names):
        raise ValueError('joint mapping')
    if len(signs)!=2 or any(s not in (-1,1) for s in signs):
        raise ValueError('joint signs')
    return tuple(s*getattr(msg,attr)[msg.name.index(n)] for n,s in zip(names,signs))
