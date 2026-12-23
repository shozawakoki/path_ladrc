"""Replay complete simulated cycle timings through a memory-only current gate."""
import argparse
import csv
import io
import json
import math
from pathlib import Path
import subprocess
import tempfile

from dry_diagnose import diagnose
from dry_monitor import reference
from dry_report import ROUTES, tracking
from path_ladrc.core import H, Observer, command, limit, velocity

ROOT = Path(__file__).resolve().parent


def build(binary, hardware):
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror',
                    '-I',str(hardware/'include'),str(ROOT/'integration/dry_current.cpp'),
                    '-o',str(binary)], check=True)


def code(x, old, dt):
    # C++ lround rounds ties away from zero. Honor the rate limit on the mA grid.
    n = math.floor(2000*dt+1e-9)
    v = int(math.copysign(math.floor(abs(x)*1000+.5),x))
    return min(old+n,max(old-n,v))


def run(binary, direction, intervals):
    payload = str(direction)+'\n'+''.join(f'{dt!r}\n' for dt in intervals)
    result = subprocess.run([str(binary)],input=payload,text=True,stdout=subprocess.PIPE,
                            check=True,timeout=15)
    rows = list(csv.DictReader(io.StringIO(result.stdout)))
    if len(rows)!=len(intervals) or not rows:
        raise ValueError('cycle count mismatch')
    obs = Observer((0.,0.,0.))
    prev, prev_dt, t = (0.,0.), H, 0.
    worst = max_round = 0.
    motion = []
    limited = zeros = 0
    for i, (record,dt) in enumerate(zip(rows, intervals),1):
        r = {k:float(v) for k,v in record.items()}
        if (not all(map(math.isfinite,r.values())) or r['seq']!=i or r['dt']!=dt
                or abs(r['t_start']-t)>1e-10 or abs(r['t_end']-t-dt)>1e-10):
            raise ValueError(f'bad interval {i}')
        raw = command(obs.z,obs.pose[2],reference(direction,t))
        expected = limit(raw,prev,.5,2.,prev_dt)
        request = (r['rawR'],r['rawL'])
        bounded = (r['limitedR'],r['limitedL'])
        worst = max(worst,*(abs(x-y) for x,y in zip(raw+expected,request+bounded)))
        if worst>1e-7:
            raise ValueError(f'current or ESO mismatch {i}')
        cr,cl = [code(u,round(old*1000),prev_dt) for u,old in zip(bounded,prev)]
        applied = (r['appliedR'],r['appliedL'])
        if (r['left_code']!=-cl or r['right_code']!=cr or
                any(abs(u-c*.001)>1e-12 for u,c in zip(applied,(cr,cl))) or
                any(abs(u)>.5 or abs(u-old)>2*prev_dt+1e-12 for u,old in zip(applied,prev))):
            raise ValueError(f'code order, sign, cap or slew mismatch {i}')
        max_round = max(max_round,*(abs(u-v) for u,v in zip(applied,bounded)))
        limited += any(abs(u-v)>1e-10 for u,v in zip(request,bounded))
        zeros += (cr==cl==0)
        pose = (r['x'],r['y'],r['yaw'])
        obs.advance(pose,applied,dt)
        t = r['t_end']
        v,w = velocity(r['qR'],r['qL'])
        motion.append(dict(t=t,dt=dt,x=pose[0],y=pose[1],yaw=pose[2],v=v,omega=w))
        prev,prev_dt = applied,dt
    summary = dict(ticks=len(rows), max_raw_or_limited_residual_A=worst,
                   max_code_rounding_A=max_round, limited_ticks=limited,
                   both_zero_code_ticks=zeros, end_pose=list(pose),
                   end_yaw_error_deg=math.degrees(pose[2]-direction*math.pi/2),
                   end_distance_m=math.hypot(pose[0]-(0 if direction else .5),pose[1]),
                   end_v_m_s=v,end_omega_rad_s=w,
                   motion_rmse=tracking(motion,direction,7.365 if direction else 4.690))
    return result.stdout, summary


def check(binary, directory):
    verified = diagnose(directory)
    c = verified['controller']
    if not c:
        raise ValueError('requires --capture with controller/cycles.csv')
    with (directory/'controller'/'cycles.csv').open(newline='') as f:
        data = list(csv.DictReader(f))[:-1]
    if len(data)!=c['ticks']:
        raise ValueError('capture changed')
    intervals = []
    previous = 0.
    for n,row in enumerate(data,1):
        if int(row['seq'])!=n or int(row['phase'])!=1:
            raise ValueError('bad source sequence')
        t = float(row['t'])
        intervals.append(t-previous)
        previous = t
    # Link ROS omissions to actual, independently captured read intervals.
    evidence = []
    for g in verified['gap_events']:
        for n in range(g['first'],g['last']+1):
            i = n-1
            evidence.append(dict(seq=n,t_s=float(data[i]['t']),dt_ms=intervals[i]*1000,
                                 next_dt_ms=intervals[i+1]*1000 if n<len(data) else None,
                                 read_gap_ms=(int(data[i]['steady_ns'])-int(data[i-1]['steady_ns']))*1e-6
                                 if i else None))
    direction = int(data[0]['direction'])
    text,replay = run(binary,direction,intervals)
    report = dict(route=ROUTES[direction],mode='offline_simulated_codes_only',
                  ros_status=verified['ros_status'],missing_ros=verified['missing'],
                  missing_controller=c['missing'],captured_at_ros_gaps=evidence,
                  captured_end_yaw_error_deg=c['end_yaw_error_deg'],
                  captured_end_distance_m=c['end_distance_m'],quantized=replay)
    output=json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)
    (directory/'dry_codes.csv').write_text(text)
    (directory/'dry_codes.json').write_text(output+'\n')
    print(output)
    print('Saved',directory/'dry_codes.json')
    return report


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories',type=Path,nargs='+')
    args = parser.parse_args()
    failed = False
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp)/'replay'
        build(binary,ROOT.parent/'zlac8015d_hardware')
        for folder in args.directories:
            try:
                check(binary,folder)
            except (ValueError,KeyError,TypeError,OSError,subprocess.SubprocessError) as exc:
                failed = True
                print('CHECK',folder,exc)
    raise SystemExit(2 if failed else 0)
