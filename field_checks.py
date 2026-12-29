"""Read only saved CSV files, without ROS or CAN. No pass/fail inference."""
import argparse
import csv
import json
import math
from pathlib import Path


def phase(route,t):
    if t>=route.T:
        return 'hold'
    if route.shape=='straight':
        return 'line1'
    i,k=divmod(t/.005+1e-8,route.line+route.turn)
    return ('line' if k<route.line else 'turn')+str(int(i)+1)


def rows(folder,name):
    path=folder/(name+'.csv')
    if path.exists():
        with path.open() as f:
            yield from csv.DictReader(f)


def check(folder):
    from path_ladrc.core import Route
    meta=json.loads((folder/'meta.json').read_text())
    cfg=meta['cfg']
    route=Route(cfg['shape'],cfg['vmax'],cfg['wmax'],cfg['side'])
    summary=json.loads((folder/'summary.json').read_text())
    out=dict(mode=summary['mode'],result=summary['result'],reason=summary['reason'],
             route=cfg['shape'],side=cfg['side'],trial=cfg['trial'],T=route.T,
             stop=summary.get('stop'),segments={},peaks={},ticks=0,sent_ticks=0)
    first=last=None
    for row in rows(folder,'samples'):
        t=float(row['t'])
        name=phase(route,t)
        seg=out['segments'].setdefault(name,dict(first_s=t,n=0))
        seg.update(last_s=t,n=seg['n']+1)
        out['ticks']+=1
        sent=int(row['sent'])
        out['sent_ticks']+=sent
        if first is None: first=int(row['ros_ns'])
        last=int(row['ros_ns'])
        values=dict(dt_ms=float(row['dt'])*1000,cross_mm=float(row['cross_m'])*1000,
                    along_mm=float(row['along_m'])*1000,yaw_deg=math.degrees(float(row['yaw_error_rad'])),
                    omega_rad_s=float(row['omega']),v_m_s=float(row['v']))
        for key in ('ekf','gps','imu','gga','velocity','current','position'):
            if row.get(key+'_age'):
                values[key+'_age_ms']=1000*float(row[key+'_age'])
        for k in ('imu_delta_deg','encoder_delta_deg','imu_minus_encoder_deg'):
            if row.get(k): values[k]=float(row[k])
        for wheel in 'RL':
            if sent: values['sent_'+wheel+'_A']=float(row['limited_'+wheel+'_A'])
            k='meas_'+wheel+'_A'
            if row.get(k): values[k]=float(row[k])
        for k,v in values.items():
            if abs(v)>abs(out['peaks'].get(k,{}).get('value',0)) or k not in out['peaks']:
                out['peaks'][k]=dict(t=t,value=v)
            seg['max_abs_'+k]=max(abs(v),seg.get('max_abs_'+k,0))
    if out['ticks']>1 and t>0: out['control_Hz']=(out['ticks']-1)/t
    for topic in ('gga','ekf','joint','gps'):
        prev=start=None
        n=fixed=0
        max_gap=0
        for r in rows(folder,topic):
            stamp=int(r['stamp_ns'])
            if first is None or not first<=stamp<=last: continue
            if prev is not None:
                max_gap=max(max_gap,stamp-prev)
            else: start=stamp
            prev=stamp
            n+=1
            if topic=='gga' and r['fix']=='4': fixed+=1
        if n:
            out[topic]=dict(n=n,max_gap_ms=max_gap/1e6 if n>1 else None,
                            Hz=(n-1)*1e9/(prev-start) if prev>start else None)
            if topic=='gga': out[topic]['fix4_fraction']=fixed/n
    if cfg.get('correction')=='before_fusion' and all(
            (folder/name).is_file() for name in ('gps_antenna_map.csv','gps_axle_map.csv')):
        from antenna import audit
        out['antenna']=audit(folder)
    (folder/'checks.json').write_text(json.dumps(out,indent=2))
    if out['segments']:
        keys=sorted(set().union(*(d.keys() for d in out['segments'].values())))
        with (folder/'segments.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=['segment',*keys])
            w.writeheader()
            for name,d in out['segments'].items(): w.writerow(dict(segment=name,**d))
    return out


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    print(json.dumps(check(p.parse_args().folder),indent=2))
