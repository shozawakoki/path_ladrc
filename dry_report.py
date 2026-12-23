"""Offline diagnostics for the isolated ros2_control simulation. No ROS dependency."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

from path_ladrc.core import H, R, Route

ROUTES = {0: 'straight', 1: 'left', -1: 'right'}
FIELDS = ('seq phase direction missing t dt x y yaw v omega qR qL simR simL').split()
RUN_FIELDS = ('rawR rawL residual_A px py z1x z1y z2x z2y z3x z3y').split()


def distribution(values):
    """Nearest-rank p99. Inputs in seconds, outputs in ms."""
    ms = sorted(1000 * x for x in values)
    return dict(min=min(ms), median=statistics.median(ms),
                p99=ms[math.ceil(.99 * len(ms))-1], max=max(ms))


def load_rows(directory):
    status = json.loads((directory/'status.json').read_text())
    if status.get('complete') is not True or status.get('log_error') or status.get('reason') != 'complete':
        raise ValueError(f'incomplete trial: {status}')
    cfg = json.loads((directory/'meta.json').read_text())['cfg']
    if cfg.get('mode') != 'dry' or cfg.get('synthetic') is not True:
        raise ValueError('expected synthetic dry trial')
    rows = []
    with (directory/'dry.csv').open(newline='') as stream:
        for line, record in enumerate(csv.DictReader(stream), 2):
            try:
                row = {k: float(record[k]) for k in FIELDS}
                if row['phase'] == 1:
                    row.update({k: float(record[k]) for k in RUN_FIELDS})
                if not all(map(math.isfinite, row.values())):
                    raise ValueError('nonfinite value')
                row['stamp_ns'] = int(record['stamp_ns'])
            except (TypeError, ValueError, KeyError) as exc:
                raise ValueError(f'invalid dry.csv line {line}: {exc}') from exc
            rows.append(row)
    if len(rows) < 3 or rows[-1]['phase'] != 2:
        raise ValueError('missing terminal event')
    end = rows.pop()
    last = rows[-1]
    if (any(end[k] != last[k] for k in ('seq', 't', 'direction')) or
            any(end[k] != 0 for k in ('dt', 'missing', 'simR', 'simL'))):
        raise ValueError('inconsistent terminal event')
    prev = 0.
    for seq, r in enumerate(rows, 1):
        if (r['phase'] != 1 or r['seq'] != seq or r['missing'] or
                r['direction'] != last['direction'] or r['direction'] not in ROUTES):
            raise ValueError(f'phase, direction or sequence error at cycle {seq}')
        if not (0 < r['dt'] <= .025 and abs(r['t']-prev-r['dt']) < 1e-9):
            raise ValueError(f'bad dt at cycle {seq}')
        if not (0 <= r['residual_A'] <= 1e-7):
            raise ValueError(f'current residual at cycle {seq}')
        prev = r['t']
    return rows


def tracking(rows, direction, duration):
    # All runs start from known rest. Interpolate only between adjacent valid rows.
    # Recompute references at the evaluation instants, not the CSV command epoch.
    route = Route('square' if direction else 'straight', .2, .4, .5)
    previous = dict.fromkeys(('x', 'y', 'yaw', 't', 'v', 'omega'), 0.)
    j = 0
    errors = []
    for i in range(round(duration/H)+1):
        t = i * H
        while rows[j]['t'] < t:
            previous = rows[j]
            j += 1
        current = rows[j]
        f = (t-previous['t']) / current['dt']
        x, y, yaw, v, w = (previous[k]+f*(current[k]-previous[k])
                           for k in ('x', 'y', 'yaw', 'v', 'omega'))
        if direction:
            ref = route.at(route.line*H+t)
            xd, yd, hd, vd, wd = 0., 0., direction*ref.theta_ref, 0., direction*ref.omega_ref
        else:
            ref = route.at(t)
            xd, yd, hd, vd, wd = ref[:5]
        errors.append((math.hypot(x-xd, y-yd), math.remainder(yaw-hd, math.tau),
                       v-vd, w-wd))
    return {key: math.sqrt(statistics.fmean(x*x for x in values))
            for key, values in zip(('center_m', 'yaw_rad', 'v_m_s', 'omega_rad_s'), zip(*errors))}


def analyze(directory):
    return summarize(load_rows(directory))


def summarize(rows):
    last = rows[-1]
    d = int(last['direction'])
    route = Route('square', .2, .4, .5)
    duration = H * (route.turn if d else route.line)
    if last['t']+1e-10 < duration+5 or rows[-2]['t']+1e-10 >= duration+5:
        raise ValueError('unexpected end time')
    periods = [r['dt'] for r in rows]
    stamp_gaps = [(b['stamp_ns']-a['stamp_ns'])*1e-9 for a,b in zip(rows, rows[1:])]
    if min(stamp_gaps) <= 0:
        raise ValueError('nonmonotone ROS stamp')
    def peak(k):
        return max(abs(r[k]) for r in rows)
    wheels = {}
    for side in ('R', 'L'):
        q = 'q'+side
        travel = R*math.fsum((a+b[q])*.5*b['dt'] for a,b in
                               zip([0.]+[r[q] for r in rows[:-1]], rows))
        wheels[side] = dict(travel_m=travel, raw_peak_A=peak('raw'+side),
                            simulated_peak_A=peak('sim'+side),
                            limited_ticks=sum(abs(r['sim'+side]-r['raw'+side])>1e-9 for r in rows))
    return dict(route=ROUTES[d], ticks=len(rows), missing=0, elapsed_s=last['t'],
                rate_Hz=len(rows)/math.fsum(periods), dt_ms=distribution(periods),
                abs_jitter_ms=distribution([abs(t-H) for t in periods]),
                dt_over_10ms=sum(t > .010+1e-12 for t in periods),
                ros_stamp_gap_ms=distribution(stamp_gaps),
                motion_s=duration, motion_rmse=tracking(rows, d, duration),
                end_pose=[last[k] for k in ('x','y','yaw')],
                end_distance_m=math.hypot(last['x']-(0. if d else .5), last['y']),
                end_yaw_error_deg=math.degrees(math.remainder(last['yaw']-d*math.pi/2, math.tau)),
                wheels=wheels, max_current_residual_A=peak('residual_A'),
                reconstructed_eso=dict(
                    peak_position_error_m=max(math.hypot(r['px']-r['z1x'],r['py']-r['z1y']) for r in rows),
                    peak_speed_m_s=max(math.hypot(r['z2x'],r['z2y']) for r in rows),
                    peak_disturbance_m_s2=max(math.hypot(r['z3x'],r['z3y']) for r in rows)))


def report(directory, quiet=False):
    result = analyze(directory)
    out = directory/'dry_summary.json'
    data = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    out.write_text(data+'\n')
    if not quiet:
        print(data)
    print('Saved', out)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+', help='dry_... trial directories')
    args = parser.parse_args()
    failed = False
    for directory in args.directories:
        try:
            report(directory)
        except (OSError, KeyError, TypeError, ValueError) as exc:
            print('CHECK', directory, exc)
            failed = True
    raise SystemExit(2 if failed else 0)
