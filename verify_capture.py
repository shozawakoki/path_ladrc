"""Standalone cross-check of C++ capture, intentional ROS telemetry gaps and replay."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from dry_monitor import Trace
from dry_diagnose import diagnose


def trial(d, path, omitted):
    trace = Trace()
    rows = []
    t = path/'controller'
    path.mkdir()
    (path.parent/str(d)).rename(t)
    with (t/'cycles.csv').open() as stream:
        for rec in csv.DictReader(stream):
            r = {k:float(v) for k,v in rec.items()}
            if r['phase']==1 and r['seq'] in omitted:
                continue
            def entry(side):
                return dict(dry_direction=d,dry_time=r['t'],dry_ack=r['seq'],
                            dry_phase=r['phase'],position=r['pos'+side],velocity=r['q'+side],
                            sim_requested_a=r['raw'+side],sim_applied_a=r['sim'+side])
            rows.append(dict(stamp_ns=int(rec['stamp_ns']),**trace.read(entry('R'),entry('L'))))
    with (path/'dry.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)
    (path/'meta.json').write_text(json.dumps(dict(cfg=dict(synthetic=True,mode='dry'))))
    (path/'status.json').write_text(json.dumps(dict(
        reason='incomplete_telemetry' if omitted else 'complete',complete=not omitted)))
    s=diagnose(path)
    c=s['controller']
    if (s['missing']!=len(omitted) or c['ticks']!=s['final_seq'] or c['missing']
            or c['max_current_residual_A']>1.e-8):
        raise ValueError('unexpected replay')
    print(s['route'],'ROS missing',s['missing'],'captured',c['ticks'],
          'max residual A',c['max_current_residual_A'])
    # A missing source interval must not be reconstructed.
    lines=(t/'cycles.csv').read_text().splitlines()
    (t/'cycles.csv').write_text('\n'.join(lines[:10]+lines[11:])+'\n')
    try:
        diagnose(path)
    except ValueError:
        return
    raise ValueError('corrupt source trace accepted')


def verify(source):
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        binary=root/'check'
        subprocess.run(['g++','-std=c++17','-pthread','-Wall','-Wextra','-Werror',
                        '-I',str(source/'include'),str(source/'tests/test_path_capture.cpp'),
                        '-o',str(binary)],check=True)
        subprocess.run([str(binary),tmp],check=True)
        for d, omitted in [(0,set()), (1,{15,16,882}), (-1,{1,2473})]:
            trial(d,root/('trial_'+str(d)),omitted)


if __name__=='__main__':
    verify(Path(sys.argv[1]))
