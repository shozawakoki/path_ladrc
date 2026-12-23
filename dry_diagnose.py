"""Locate telemetry holes, without interpolation. Optionally check an independent plant trace."""
import argparse
import csv
import json
import math
from pathlib import Path

from dry_monitor import Trace
from dry_report import ROUTES, distribution, summarize, FIELDS


def read_csv(path, fields, timestamps):
    with path.open(newline='') as stream:
        for i, record in enumerate(csv.DictReader(stream), 2):
            try:
                row = {k: float(record[k]) for k in fields}
                if row['phase'] == 1:
                    for name in ('rawR','rawL'):
                        row[name] = float(record[name])
                if not all(map(math.isfinite, row.values())):
                    raise ValueError('nonfinite field')
                for name in timestamps:
                    row[name] = int(record[name])
                if (row['phase'] not in (1,2) or row['direction'] not in ROUTES or
                        row['seq'] < 1 or not row['seq'].is_integer()):
                    raise ValueError('invalid state')
                row['seq'] = int(row['seq'])
            except (KeyError, ValueError, TypeError) as e:
                raise ValueError(f'{path.name} line {i}: {e}') from e
            yield row


def gaps(rows):
    if not rows or rows[-1]['phase'] != 2:
        raise ValueError('terminal event missing')
    previous = dict(seq=0, t=0., stamp_ns=None, phase=1)
    events, periods = [], []
    missing = 0
    for row in rows:
        if row['direction'] != rows[-1]['direction'] or previous['phase'] == 2:
            raise ValueError('unexpected route or terminal event')
        active = row['phase'] == 1
        skip = row['seq'] - previous['seq'] - int(active)
        span = row['t'] - previous['t']
        if (skip < 0 or span < 0 or ((skip > 0 or active) != (span > 0))
                or abs(row['dt']-span) > 1e-9):
            raise ValueError('sequence or elapsed time disagreement')
        if skip:
            missing += skip
            events.append(dict(first=previous['seq']+1, last=row['seq']-int(active),
                               count=skip, from_s=previous['t'], to_s=row['t'],
                               span_ms=1000*span, next_is_terminal=not active,
                               stamp_gap_ms=None if previous['stamp_ns'] is None else
                               (row['stamp_ns']-previous['stamp_ns'])*1e-6))
        elif active:
            periods.append(span)
        if row['missing'] != missing:
            raise ValueError('missing counter and sequence disagree')
        previous = row
    end = rows[-1]
    if end['simR'] or end['simL'] or end['t'] <= 0:
        raise ValueError('bad terminal state')
    return dict(route=ROUTES[end['direction']], final_seq=end['seq'],
                received=len(rows)-1, missing=missing, gap_events=events,
                mean_rate_from_terminal_Hz=end['seq']/end['t'],
                observed_single_periods=len(periods),
                observed_single_dt_ms=distribution(periods) if periods else None,
                end_yaw_deg=math.degrees(end['yaw']))


def replay(path, received):
    """Recompute ESO only on a separate, complete C++ read() capture."""
    data = list(read_csv(path, 'seq phase direction t posR posL qR qL simR simL'.split(),
                         ('stamp_ns','steady_ns')))
    if len(data) != received[-1]['seq']+1 or data[-1]['phase'] != 2:
        raise ValueError('C++ trace missing or incomplete')
    trace, rows = Trace(), []
    for i, r in enumerate(data):
        terminal = i == len(data)-1
        if r['seq'] != i+int(not terminal) or r['phase'] != (2 if terminal else 1):
            raise ValueError('C++ sequence error')
        if terminal and r['t'] != data[i-1]['t']:
            raise ValueError('invalid C++ terminal time')
        def wheel(side):
            return dict(dry_direction=r['direction'], dry_time=r['t'], dry_ack=r['seq'],
                        dry_phase=r['phase'], position=r['pos'+side], velocity=r['q'+side],
                        sim_applied_a=r['sim'+side], sim_requested_a=r.get('raw'+side,0.))
        row = trace.read(wheel('R'),wheel('L'))
        if row['missing']:
            raise ValueError('C++ capture hole')
        row['stamp_ns'] = r['stamp_ns']
        rows.append(row)
    # Use only actual shared observations. A terminal notification has its own row.
    for obs in received:
        other = rows[obs['seq']-1 if obs['phase']==1 else -1]
        keys = ['direction','phase','t','qR','qL','simR','simL']
        if obs['phase']==1:
            keys.extend(['rawR','rawL'])
        if any(abs(obs[k]-other[k])>1e-10 for k in keys):
            raise ValueError(f"ROS / C++ mismatch at {obs['seq']}")
    result = summarize(rows[:-1])
    intervals = [(b['steady_ns']-a['steady_ns'])*1e-9 for a,b in zip(data,data[1:-1])]
    if not intervals or min(intervals)<=0:
        raise ValueError('invalid monotonic timestamps')
    result['read_steady_gap_ms'] = distribution(intervals)
    return result


def diagnose(directory):
    cfg = json.loads((directory/'meta.json').read_text())['cfg']
    status = json.loads((directory/'status.json').read_text())
    if cfg.get('mode')!='dry' or cfg.get('synthetic') is not True:
        raise ValueError('synthetic dry trials only')
    if status.get('log_error') or status.get('reason') not in ('complete','incomplete_telemetry'):
        raise ValueError(f'ineligible log: {status}')
    rows = list(read_csv(directory/'dry.csv', FIELDS, ('stamp_ns',)))
    result = gaps(rows)
    if (status.get('reason')=='complete') != (result['missing']==0):
        raise ValueError('status and sequence disagree')
    result['ros_status'] = status['reason']
    if cfg.get('capture_route') and result['route'] != cfg['capture_route']:
        raise ValueError('wrong route')
    native = directory/'controller'/'cycles.csv'
    if native.is_file():
        result['controller'] = replay(native,rows)
    elif cfg.get('capture_route'):
        raise ValueError('missing controller/cycles.csv, check hardware build')
    else:
        result['controller'] = None
    return result


def report(directory):
    result = diagnose(directory)
    output = directory/'dry_diagnostics.json'
    text = json.dumps(result,indent=2,allow_nan=False)
    output.write_text(text+'\n')
    print(text)
    print('Saved',output)
    return result


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories',type=Path,nargs='+')
    failed = False
    for directory in parser.parse_args().directories:
        try:
            report(directory)
        except (ValueError,TypeError,KeyError,OSError) as e:
            print('CHECK',directory,e)
            failed = True
    raise SystemExit(2 if failed else 0)
