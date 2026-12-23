"""Summarize clock and measurement health without opening a ROS graph."""
import csv, math, sys, json
from pathlib import Path

d=Path(sys.argv[1])
c=json.loads((d/'meta.json').read_text())['cfg']
for i,k in enumerate(['ekf','gps','joint','current','quality','samples','imu','odom','wheel_imu','combine','gga']):
    f=d/(k+'.csv')
    if not f.exists():
        print(k,'not recorded')
        continue
    with f.open() as stream:
        rows=list(csv.DictReader(stream))
    print(k,len(rows))
    for field in ['dt','gap','latency','ekf_age','joint_age','gps_age','current_age','quality_age']:
        if not rows or field not in rows[0]:
            continue
        values=[float(a[field]) for a in rows[int(field in ('dt','gap')):]]
        v=sorted(x for x in values if math.isfinite(x))
        if not v:
            continue
        print(field,'median/p99/max [ms]',*(round(v[int(p*(len(v)-1))]*1000,4)
                                           for p in (.5,.99,1)))
        if field in ('gap','dt'):
            print('rate [Hz]',len(v)/sum(v) if sum(v)>0 else None)
            if i<3 or field=='dt':
                limit=c['max_dt'] if field=='dt' else c['ages'][i]
                print('over threshold',sum(x>limit for x in v))
    if k=='samples' and rows and 'rawR' in rows[0]:
        peak=[max(abs(float(r['rawR'])),abs(float(r['rawL']))) for r in rows]
        print('peak raw A',max(peak),'ticks exceeding cap',sum(x>c['cap'] for x in peak))
