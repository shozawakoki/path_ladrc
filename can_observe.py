"""Receive only. No ROS, no NMT/SDO, no socket writes and no link configuration."""
import argparse
import collections
import csv
import datetime
import json
import math
from pathlib import Path
import socket
import struct
import subprocess
import time

FRAME = struct.Struct('=IB3x8s')
FORMATS = {0x181: ('velocity', '<ii', math.pi/300),
           0x281: ('current', '<hh', .1), 0x381: ('position', '<ii', 1)}
CONTROL = {0, 0x201, 0x301, 0x401, 0x501, 0x601}


def decode(raw):
    if len(raw) != FRAME.size:
        raise ValueError('unexpected frame size')
    ident, dlc, data = FRAME.unpack(raw)
    if dlc > 8:
        raise ValueError('invalid DLC')
    data = data[:dlc]
    if ident & 0xe0000000:
        return ident, data.hex(), 'flagged', None, None
    if ident in FORMATS:
        kind, fmt, scale = FORMATS[ident]
        if len(data) != struct.calcsize(fmt):
            return ident, data.hex(), 'unexpected_dlc', None, None
        left, right = struct.unpack(fmt, data)
        if kind == 'position':
            return ident, data.hex(), kind, right, left
        return ident, data.hex(), kind, right*scale, -left*scale
    kind = 'control_candidate' if ident in CONTROL else 'other'
    if ident == 0x701 and dlc == 1:
        kind = 'heartbeat_candidate'
    return ident, data.hex(), kind, None, None


def summarize(rows, duration_ns, delta):
    result = {'elapsed_s':duration_ns/1e9, 'frames':len(rows), 'counter_delta':delta,
              'ids':dict(collections.Counter(hex(r[1]) for r in rows)),
              'control_candidates':sum(r[3]=='control_candidate' for r in rows),
              'unexpected_dlc':sum(r[3]=='unexpected_dlc' for r in rows),
              'drive_state':'unknown'}
    for name, _, _ in FORMATS.values():
        group = [r for r in rows if r[3]==name]
        t = [r[0] for r in group]
        gaps = [(b-a)/1e6 for a,b in zip(t,t[1:])]
        stats = {'n':len(t), 'max_rx_gap_ms':max(gaps,default=None),
                 'Hz':(len(t)-1)*1e9/(t[-1]-t[0]) if t and t[-1]>t[0] else None}
        if t:
            stats.update(first_ms=t[0]/1e6, tail_ms=(duration_ns-t[-1])/1e6)
            if name!='position':
                stats.update(over30ms=sum(g>30 for g in gaps),
                             abs_peak_RL=[max(abs(r[i]) for r in group) for i in (4,5)])
            else:
                stats['changed_RL']=[any(r[i]!=group[0][i] for r in group) for i in (4,5)]
        result[name]=stats
    if result['control_candidates'] or delta.get('tx_packets',0):
        result['observation']='BUS_ACTIVITY_REVIEW'
    elif not rows:
        result['observation']='NO_FRAMES'
    elif any(result[n]['n']<2 for n,_,_ in FORMATS.values()):
        result['observation']='INCOMPLETE_TPDO'
    else:
        result['observation']='TPDO_OBSERVED'
    return result


def counters(iface):
    root = Path('/sys/class/net')/iface/'statistics'
    return {k:int((root/k).read_text()) for k in
            ('tx_packets','rx_packets','rx_dropped','rx_errors','tx_errors')}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface',required=True,choices=['can0'])
    parser.add_argument('--seconds',type=int,default=15,choices=range(1,61),metavar='1..60')
    args=parser.parse_args()
    iface=args.interface
    out=Path.home()/'ladrc_trials'/'can_observe'/datetime.datetime.now(
        datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    out.mkdir(parents=True)
    print('RX only. No drive status verification.',out,flush=True)
    def snapshot(name):
        info=subprocess.run(['ip','-details','-statistics','link','show','dev',iface],
                            capture_output=True,text=True)
        (out/name).write_text(info.stdout+info.stderr)
        if info.returncode:
            raise RuntimeError(info.stderr.strip())
        return counters(iface)
    rows=[]
    try:
        before=snapshot('before.txt')
        with socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus:
            bus.bind((iface,))
            bus.settimeout(.1)
            start=time.monotonic_ns()
            end=start+args.seconds*10**9
            while time.monotonic_ns()<end:
                try:
                    raw=bus.recv(72)
                except socket.timeout:
                    continue
                now=time.monotonic_ns()
                if now>end:
                    break
                rows.append((now-start,*decode(raw)))
                if len(rows)>=250000:
                    raise RuntimeError('capture limit')
        after=snapshot('after.txt')
        result=summarize(rows,end-start,{k:after[k]-v for k,v in before.items()})
        result.update(interface=iface,assumed_node_id=1,git=subprocess.run(
            ['git','rev-parse','HEAD'],cwd=Path(__file__).resolve().parent,
            capture_output=True,text=True).stdout.strip())
    except (OSError,ValueError,RuntimeError,KeyboardInterrupt) as exc:
        result={'observation':'INTERRUPTED_OR_ERROR','error':repr(exc)}
    with (out/'frames.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['rx_elapsed_ns','id_decimal','payload_hex','kind','R','L'])
        w.writerows(rows)
    text=json.dumps(result,indent=2)
    (out/'summary.json').write_text(text+'\n')
    print(text)
    if result['observation']=='INTERRUPTED_OR_ERROR':
        raise SystemExit(2)


if __name__=='__main__':
    main()
