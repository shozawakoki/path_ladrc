"""Body-frame lever arm in metres. Applied before courtyard EKF fusion."""
from copy import deepcopy
import math

OFFSET=(0.0,0.215)
AXLE_GPS='/path_ladrc/gnss_axle'


def axle_message(msg):
    p=msg.pose.pose
    q=p.orientation
    if not all(map(math.isfinite,(p.position.x,p.position.y,q.x,q.y,q.z,q.w))):
        raise ValueError('nonfinite GNSS pose')
    norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
    if abs(norm-1)>.001 or abs(q.x)+abs(q.y)>1e-6:
        raise ValueError('expected planar GNSS orientation')
    # Same fix, same frame and heading convention as orange_gnss.
    c=(q.w*q.w-q.z*q.z)/norm
    s=2*q.z*q.w/norm
    dx,dy=OFFSET
    out=deepcopy(msg)
    out.pose.pose.position.x-=c*dx-s*dy
    out.pose.pose.position.y-=s*dx+c*dy
    return out


def audit(folder):
    """Check matched antenna and centre rows after stopping, using original stamps."""
    import csv
    def read(name):
        with (folder/(name+'.csv')).open() as f:
            return {int(r['stamp_ns']):r for r in csv.DictReader(f)}
    raw=read('gps_antenna_map')
    axle=read('gps_axle_map')
    matched=raw.keys() & axle.keys()
    errors=[]
    distances=[]
    for t in matched:
        x=float(axle[t]['x'])-float(raw[t]['x'])
        y=float(axle[t]['y'])-float(raw[t]['y'])
        h=float(raw[t]['yaw_rad'])
        dx,dy=OFFSET
        errors.append(math.hypot(x+dx*math.cos(h)-dy*math.sin(h),
                                 y+dx*math.sin(h)+dy*math.cos(h)))
        distances.append(math.hypot(x,y))
    return dict(matched=len(matched),antenna_only=len(raw)-len(matched),
                axle_only=len(axle)-len(matched),min_m=min(distances,default=None),
                max_m=max(distances,default=None),max_projection_error_m=max(errors,default=None))
