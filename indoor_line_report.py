"""Offline analysis for indoor_line.py auto captures. No ROS or CAN access."""
import argparse
import csv
import json
import math
from pathlib import Path
import struct
from path_ladrc.core import R, Observer, Route, command


def runs(times, flags, durations):
    longest = current = total = 0.
    first = None
    for t, flag, dt in zip(times, flags, durations):
        if flag:
            if first is None:
                first = t
            current += dt
            total += dt
            longest = max(longest, current)
        else:
            current = 0.
    return dict(first_s=first, longest_s=longest, total_s=total)


def packets(path, origin):
    with path.open() as f:
        for row in csv.DictReader(f):
            ident, size, data = struct.unpack('=IB3x8s', bytes.fromhex(row['frame']))
            t = float(row['t']) - origin
            if ident == 0x201 and t >= 0:
                if size != 4 or not math.isfinite(t):
                    raise ValueError('invalid RPDO')
                left, right = struct.unpack_from('<hh', data)
                yield t, right*.001, -left*.001


def metrics(rows,meta,route):
    """Linear resampling on the 5 ms trial grid. Never extrapolate."""
    from path_ladrc.core import H, velocity
    if meta['result']!='COMPLETE':
        return {'arrival':'ABORTED'}
    data=[(r['t'],r['x'],r['y'],*velocity(r['qR'],r['qL'])) for r in rows]
    end=meta.get('terminal_observation')
    if end:
        data.append(tuple(end[k] for k in ('t','x','y','v','omega')))
    if (len(data)<2 or data[0][0]!=0 or any(not all(map(math.isfinite,r)) for r in data)
            or any(not 0<b[0]-a[0]<=.020000001 for a,b in zip(data,data[1:]))):
        return {'arrival':'NA','reason':'clock or gap'}
    path=[]; ev=[]; ew=[]; hold=[]; tail=[]
    j=0
    start=arrival=None
    for k in range(route.steps+1001):
        t=k*H
        if t>data[-1][0]: break
        while data[j+1][0]<t: j+=1
        a,b=data[j:j+2]
        f=(t-a[0])/(b[0]-a[0])
        x,y,v,w=[u+f*(z-u) for u,z in zip(a[1:],b[1:])]
        dist=math.hypot(x-route.side,y)
        if k<=route.steps:
            ref=route.at(t)
            path.append(math.hypot(x-max(0,min(route.side,x)),y))
            ev.append(v-ref.v_ref)
            ew.append(w-ref.omega_ref)
        else:
            hold.append(abs(v))
            if k>route.steps+800: tail.append(dist)
        if dist<=.05 and abs(v)<=.02 and abs(w)<=.05:
            if start is None: start=k
            if arrival is None and k-start>=200: arrival=start*H
        else: start=None
    def rms(v): return math.sqrt(sum(x*x for x in v)/len(v))
    full=len(hold)==1000
    result=dict(arrival='REACHED' if arrival is not None else 'DNF' if full else 'NA',
                arrival_s=arrival,final_mean_mm=1000*sum(tail)/200 if len(tail)==200 else None,
                final_samples=len(tail),hold_peak_abs_v_m_s=max(hold,default=None),
                observed_tail_mean_mm=1000*sum(tail)/len(tail) if tail else None)
    if len(path)==route.steps+1:
        result.update(Epath_mm=1000*rms(path),Ev_m_s=rms(ev),Eomega_rad_s=rms(ew))
    return result


def report(root):
    meta = json.loads((root/'summary.json').read_text())
    if meta['mode'] != 'auto':
        raise ValueError('auto capture required')
    with (root/'samples.csv').open() as f:
        rows = [{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]
    n = len(rows)
    if not n or n != meta['ticks'] or not all(math.isfinite(v) for r in rows for v in r.values()):
        raise ValueError('incomplete or nonfinite samples')
    tx = list(packets(root/'tx.csv', meta['control_start_elapsed']))
    if len(tx) != n+1 or tx[-1][1:] != (0.,0.) or any(b[0]<=a[0] for a,b in zip(tx,tx[1:])):
        raise ValueError('cannot pair samples with RPDOs and final zero')
    times = [r['t'] for r in rows]
    dt = [r['dt'] for r in rows]
    if times[0]!=0 or dt[0]!=0 or any(not 0<b-a or abs(b-a-d)>1e-8
                                       for a,b,d in zip(times,times[1:],dt[1:])):
        raise ValueError('invalid control timing')
    cap = meta['cap_A']
    dwell = [b[0]-a[0] for a,b in zip(tx,tx[1:])]
    route = Route('straight',meta['vmax'],1.,meta['side'])
    err = 0.
    for k,r in enumerate(rows):
        pose = r['x'],r['y'],r['theta']
        prev = tx[k-1][1:] if k else (0.,0.)
        if not k:
            obs = Observer(pose)
        else:
            obs.advance(pose,prev,r['dt'])
        raw = command(obs.z,pose[2],route.at(r['t']))
        for i,s in enumerate('RL'):
            if abs(r['limited_'+s+'_A']-tx[k][i+1])>1e-9 or abs(r['prev_'+s+'_A']-prev[i])>1e-9:
                raise ValueError('RPDO or ESO previous command mismatch')
            err=max(err,abs(r['raw_'+s+'_A']-raw[i]))
    last=rows[-1]
    result=dict(trial_result=meta['result'],reason=meta.get('reason'),ticks=n,
                last_saved_s=times[-1],zero_tx_s=tx[-1][0],raw_replay_max_error_A=err,
                last_ref_mm=1000*last['x_ref'],last_x_mm=1000*last['x'],
                last_v_m_s=last['v'],last_v_ref_m_s=last['v_ref'],
                last_z3x_m_s2=last['z3x'],
                guard_saved=runs(times,[max(abs(r['raw_'+s+'_A']) for s in 'RL')>=cap for r in rows],dt),
                wheels={})
    for i,s in enumerate('RL',1):
        cmd=[v[i] for v in tx[:-1]]
        raw=[r['raw_'+s+'_A'] for r in rows]
        meas=[r['meas_'+s+'_A'] for r in rows]
        q=[r['q'+s] for r in rows]
        high=[abs(v)>=cap-1e-9 for v in cmd]
        duration=sum(d for d,h in zip(dwell,high) if h)
        result['wheels'][s]=dict(raw_range_A=[min(raw),max(raw)],sent_range_A=[min(cmd),max(cmd)],
            measured_range_A=[min(meas),max(meas)],velocity_range_rad_s=[min(q),max(q)],
            travel_mm=1000*R*(last['pos'+s]-rows[0]['pos'+s]),
            raw_at_cap=runs(times,[abs(v)>=cap for v in raw],dt),
            tx_at_cap=runs([v[0] for v in tx[:-1]],high,dwell),
            sampled_measured_mean_at_cap_A=(sum(v*d for v,d,h in zip(meas,dwell,high) if h)/duration
                                             if duration else None))
    result['indoor_metrics']=metrics(rows,meta,route)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('trial',type=Path)
    root=p.parse_args().trial
    output=json.dumps(report(root),indent=2,allow_nan=False)
    print(output)
    (root/'indoor_line_report.json').write_text(output+'\n')
