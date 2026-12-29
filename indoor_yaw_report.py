"""Offline indoor line yaw diagnostics, including interrupted 016ca70 captures."""
import argparse
import csv
import json
import math
from pathlib import Path
from path_ladrc.core import A,B,L,R
from indoor_line_report import report


def analyze(rows):
    if not rows or any(not math.isfinite(v) for r in rows for v in r.values()):
        raise ValueError('empty/nonfinite capture')
    base=rows[0]
    trace=[]
    for r in rows:
        t=r['t']
        if trace and not 0<t-trace[-1]['t']<=.020000001:
            raise ValueError('invalid interval')
        h=r['theta']
        enc=R*((r['posR']-base['posR'])-(r['posL']-base['posL']))/L
        def normal(x,y):
            return L/(A*R*B)*(-math.sin(h)*x+math.cos(h)*y)
        ff=normal(r['ddxp_ref'],r['ddyp_ref'])
        kp=9*normal(r['xp_ref']-r['z1x'],r['yp_ref']-r['z1y'])
        kd=6*normal(r['dxp_ref']-r['z2x'],r['dyp_ref']-r['z2y'])
        eso=-normal(r['z3x'],r['z3y'])
        raw=r['raw_R_A']-r['raw_L_A']
        trace.append(dict(t=t,imu_deg=math.degrees(h),encoder_deg=math.degrees(enc),
            diff_deg=math.degrees(math.remainder(h-base['theta']-enc,math.tau)),
            y_mm=1000*r['y'],py_mm=1000*r['yp'],omega=r['omega'],v=r['v'],
            qR=r['qR'],qL=r['qL'],cmd_R=r['limited_R_A'],cmd_L=r['limited_L_A'],
            delta_cmd_A=r['limited_R_A']-r['limited_L_A'],
            delta_meas_A=r['meas_R_A']-r['meas_L_A'],
            ff_A=ff,kp_A=kp,kd_A=kd,eso_A=eso,
            raw_residual_A=raw-(ff+kp+kd+eso)))
    def first(th):
        return next((r['t'] for r in trace if abs(r['imu_deg'])>=th),None)
    def peak(key):
        r=max(trace,key=lambda v:abs(v[key]))
        return dict(t=r['t'],value=r[key])
    result=dict(first_abs_yaw_s={str(k):first(k) for k in (1,3,5,7,8)},
                signed_peaks={k:peak(k) for k in ('diff_deg','omega','y_mm','py_mm','delta_cmd_A')},
                max_decomposition_error_A=abs(peak('raw_residual_A')['value']),
                last_saved=trace[-1])
    return result,trace


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('trial',type=Path)
    root=p.parse_args().trial
    audit=report(root)
    meta=json.loads((root/'summary.json').read_text())
    with (root/'samples.csv').open() as f:
        rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]
    out,trace=analyze(rows)
    out.update(result=meta['result'],reason=meta.get('reason'),end_pose=meta['end_pose'],
               zero_tx_s=audit['zero_tx_s'],raw_replay_max_error_A=audit['raw_replay_max_error_A'])
    with (root/'yaw_trace.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(trace[0]))
        w.writeheader()
        w.writerows(trace)
    text=json.dumps(out,indent=2,allow_nan=False)
    (root/'yaw_summary.json').write_text(text+'\n')
    print(text)
    print('Last 2 s, sampled ~100 ms. Angles deg, y and py mm, currents R-L in A.')
    keys='t imu_deg encoder_deg y_mm py_mm omega delta_cmd_A delta_meas_A kp_A kd_A eso_A'.split()
    print(' '.join(keys))
    next_t=trace[-1]['t']-2.
    for r in trace:
        if r['t']>=next_t or r is trace[-1]:
            print(' '.join(f'{r[k]:.4f}' for k in keys))
            next_t+=.1


if __name__=='__main__':
    main()
