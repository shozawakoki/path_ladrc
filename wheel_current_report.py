"""Offline signed response summary for lifted-wheel current trials. No CAN/ROS."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

from can_feedback import count_delta, SCALE

WHEELS = ('R','L')


def percentile(values,p):
    v=sorted(values)
    i=(len(v)-1)*p
    j=int(i)
    return v[j]+(v[min(j+1,len(v)-1)]-v[j])*(i-j)


def numeric_rows(path, fields):
    with path.open(newline='') as f:
        reader=csv.DictReader(f)
        if not set(fields)<=set(reader.fieldnames or ()):
            raise ValueError('missing columns: '+str(path))
        rows=[{k:float(row[k]) for k in fields} for row in reader]
    if not rows or any(not math.isfinite(v) for row in rows for v in row.values()):
        raise ValueError('empty or nonfinite: '+str(path))
    return rows


def report(directory):
    summary=json.loads((directory/'summary.json').read_text())
    fields=['t_s','dt_s']+[f'{prefix}{side}{suffix}' for side in WHEELS for prefix,suffix in
                          [('sent_','_A'),('meas_','_A'),('q','_rad_s'),('pos_','_rad')]]
    rows=numeric_rows(directory/'samples.csv',fields)
    t=[r['t_s'] for r in rows]
    dt=[r['dt_s'] for r in rows]
    if any(b<=a for a,b in zip(t,t[1:])) or min(dt)<=0:
        raise ValueError('invalid sample timing')
    # t_s is relative to pulse start; first sample dt includes start interval.
    if max(abs((b-a)-d) for a,b,d in zip([0.]+t[:-1],t,dt))>1e-6:
        raise ValueError('inconsistent sample time')
    raw=[]
    with (directory/'frames.csv').open(newline='') as f:
        for row in csv.DictReader(f):
            if row['kind']=='position':
                raw.append((float(row['rx_elapsed_s']),int(row['R']),int(row['L'])))
    if len(raw)<2 or any(b[0]<=a[0] for a,b in zip(raw,raw[1:])):
        raise ValueError('missing or nonmonotonic encoder frames')
    result=dict(source=str(directory),trial_result=summary['result'],wheel=summary['args']['wheel'],
                direction=summary['args']['direction'],samples=len(rows),
                pulse_duration_s=t[-1],period_ms=dict(median=1000*statistics.median(dt),
                  p99=1000*percentile(dt,.99),max=1000*max(dt)),
                rate_Hz=len(rows)/t[-1],over10ms=sum(d>.010 for d in dt),
                position_frames=len(raw),wheels={},
                physical_direction_verified=False,stop=summary.get('stop',{}))
    for i,side in enumerate(WHEELS):
        cmd=[r['sent_'+side+'_A'] for r in rows]
        current=[r['meas_'+side+'_A'] for r in rows]
        speed=[r['q'+side+'_rad_s'] for r in rows]
        pos=[r['pos_'+side+'_rad'] for r in rows]
        # CAN position fields are raw R,L; left ROS-forward sign is reversed.
        count=sum(count_delta(b[i+1],a[i+1]) for a,b in zip(raw,raw[1:]))*(1 if i==0 else -1)
        moving=[j for j,v in enumerate(speed) if v!=0]
        active=[j for j,v in enumerate(cmd) if abs(v)>1e-12]
        expected_sign=0 if not active else (1 if sum(cmd)>0 else -1)
        peak_signed=max(speed,key=abs)
        w=dict(command_peak_A=max(cmd,key=abs),current_min_A=min(current),
               current_max_A=max(current),velocity_min_rad_s=min(speed),
               velocity_max_rad_s=max(speed),velocity_peak_signed_rad_s=peak_signed,
               velocity_peak_abs_rpm=abs(peak_signed)*60/math.tau,
               nonzero_velocity_samples=len(moving),
               pulse_position_change_rad=pos[-1]-pos[0],
               full_capture_net_counts=count,full_capture_net_angle_deg=math.degrees(count*SCALE),
               full_capture_nonzero_count_steps=sum(a[i+1]!=b[i+1] for a,b in zip(raw,raw[1:])),
               commanded_sign=expected_sign)
        w['current_mean_command_active_A']=statistics.mean(current[j] for j in active) if active else None
        # Avoid claiming a physical mapping from very small or single-count responses.
        if not expected_sign:
            classification='uncommanded_wheel_movement' if moving or w['full_capture_nonzero_count_steps'] else 'uncommanded_stationary'
        elif not moving or count==0:
            classification='insufficient_signed_motion'
        elif count*expected_sign<0 or peak_signed*expected_sign<0:
            classification='direction_review'
        elif abs(count)<3:
            classification='small_motion_review'
        else:
            classification='signed_feedback_consistent'
        w['classification']=classification
        result['wheels'][side]=w
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directories',nargs='+',type=Path)
    a=p.parse_args()
    for directory in a.directories:
        r=report(directory)
        text=json.dumps(r,indent=2)
        print(text)
        (directory/'wheel_report.json').write_text(text+'\n')


if __name__=='__main__':
    main()
