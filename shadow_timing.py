"""Offline timing review. Uses the exact online control window, excluding discovery."""
import argparse
import csv
import json
import math
from pathlib import Path


def stats(values):
    a=sorted(values)
    if not a or not all(math.isfinite(v) and v>=0 for v in a):
        raise ValueError('missing, invalid or negative time')
    return {key:round(a[math.ceil(p*len(a))-1],4)
            for key,p in [('median',.5),('p99',.99),('max',1.)]}


def stream(rows,start,end):
    # Include the last input already available at the first tick.
    before=[i for i,r in enumerate(rows) if int(r['rx_ns'])<=start]
    if not before:
        raise ValueError('no input at start')
    a=[r for r in rows[before[-1]:] if int(r['rx_ns'])<=end]
    def gaps(name):
        return [(int(y[name])-int(x[name]))/1e6 for x,y in zip(a,a[1:])]
    rx=gaps('rx_ns')
    stamp=gaps('stamp_ns')
    latency=[(int(r['rx_ns'])-int(r['stamp_ns']))/1e6 for r in a]
    return dict(rx_gap_ms=stats(rx),stamp_gap_ms=stats(stamp),
                header_to_rx_ms=stats(latency),rx_gt150ms=sum(x>150 for x in rx),
                stamp_gt150ms=sum(x>150 for x in stamp),
                peak_rx_gap_end_s=round((int(a[1+rx.index(max(rx))]['rx_ns'])-start)/1e9,5))


def report(d):
    def read(name):
        with (d/(name+'.csv')).open() as f:
            return list(csv.DictReader(f))
    c=json.loads((d/'meta.json').read_text())['cfg']
    st=json.loads((d/'status.json').read_text())
    if not st['complete'] or st.get('log_error') or c['mode']!='shadow' or not c['diagnostic_only']:
        raise ValueError('need a complete online shadow diagnostic')
    rows=read('samples')
    start,end=int(rows[0]['ros_ns']),int(rows[-1]['ros_ns'])
    dt=[float(r['dt'])*1000 for r in rows[1:]]
    if end<=start or min(dt)<=0:
        raise ValueError('clock')
    out=dict(ticks=len(rows),dt_ms=stats(dt),dt_gt10ms=sum(x>10 for x in dt),
             age_ms={k:stats(float(r[k+'_age'])*1000 for r in rows) for k in c['topics']},
             ekf_age_gt150ms_ticks=sum(float(r['ekf_age'])>.15 for r in rows))
    for k in ('ekf','combine','wheel_imu','joint','axle','gps'):
        if k in c['topics']:
            out[k]=stream(read(k),start,end)
    return out


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path)
    d=p.parse_args().directory
    result=report(d)
    print(json.dumps({k:result[k] for k in ('ticks','dt_ms','dt_gt10ms','age_ms',
          'ekf_age_gt150ms_ticks','ekf')},indent=2))
    path=d/'shadow_timing.json'
    data=json.dumps(result,indent=2)+'\n'
    if not path.exists():
        with path.open('x') as f:
            f.write(data)
    elif path.read_text()!=data:
        raise FileExistsError(path)
    print(path)
