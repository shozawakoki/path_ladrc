"""Explicit CANopen expedited SDO upload diagnostic. Never download or send RPDO/NMT."""
import argparse
import datetime
import json
from pathlib import Path
import socket
import time
import struct
import subprocess

from can_observe import FRAME, CONTROL, counters

# Fixed node 1 and fixed read allowlist. Expected values from e18b84d.
OBJECTS = {
    (0x6041,0): ('statusword',2,None),
    (0x6061,0): ('mode_display',1,4),
    (0x605a,0): ('quick_stop_option',2,6),
    (0x200f,0): ('command_update_mode',2,0),
    (0x1400,1): ('rpdo0_id',4,0x201),
    (0x1600,0): ('rpdo0_count',1,2),
    (0x1600,1): ('rpdo0_left',4,0x60710110),
    (0x1600,2): ('rpdo0_right',4,0x60710210),
}
for i, ident, left, right in [
    (0,0x181,0x606c0120,0x606c0220),
    (1,0x281,0x60770110,0x60770210),
    (2,0x381,0x60640120,0x60640220),
]:
    OBJECTS[(0x1800+i,1)]=(f'tpdo{i}_id',4,ident)
    OBJECTS[(0x1a00+i,0)]=(f'tpdo{i}_count',1,2)
    OBJECTS[(0x1a00+i,1)]=(f'tpdo{i}_left',4,left)
    OBJECTS[(0x1a00+i,2)]=(f'tpdo{i}_right',4,right)


def request(index, sub):
    if (index,sub) not in OBJECTS:
        raise ValueError('object outside read allowlist')
    data=struct.pack('<BHB4x',0x40,index,sub)
    return FRAME.pack(0x601,8,data)


def parse_response(raw,index,sub):
    if len(raw)!=FRAME.size:
        raise ValueError('unexpected frame size')
    ident,dlc,data=FRAME.unpack(raw)
    if ident!=0x581:
        return None
    if dlc!=8 or data[1:4]!=struct.pack('<HB',index,sub):
        raise ValueError('unexpected SDO response')
    if data[0]==0x80:
        return dict(abort=f'0x{int.from_bytes(data[4:8],"little"):08x}')
    # Only expedited, size-indicated responses. No segmented transfer.
    if data[0] not in (0x43,0x47,0x4b,0x4f):
        raise ValueError('unsupported SDO response')
    size=4-((data[0]>>2)&3)
    if size!=OBJECTS[(index,sub)][1]:
        return dict(width_mismatch=True,expected_bytes=OBJECTS[(index,sub)][1],
                    reported_bytes=size,raw_hex=data.hex(' '),command=hex(data[0]))
    v=int.from_bytes(data[4:4+size],'little')
    return dict(value=v,hex=f'0x{v:0{size*2}x}')


def receive(bus,deadline,key=None,trace=None):
    while time.monotonic()<deadline:
        try:
            raw=bus.recv(72)
        except socket.timeout:
            continue
        if len(raw)!=FRAME.size:
            raise ValueError('unexpected frame size')
        ident,_,_=FRAME.unpack(raw)
        if ident==0x581 and trace is not None:
            trace.append(raw.hex(' '))
        if ident in CONTROL or (key is None and ident==0x581):
            raise RuntimeError('other control/SDO activity: '+hex(ident))
        if key is not None:
            result=parse_response(raw,*key)
            if result is not None:
                return result
    return None


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--allow-read-requests',action='store_true',
                   help='explicitly allow SDO upload requests to node 1 via can0')
    p.add_argument('--status-only',action='store_true',help='read only 6041:00 once')
    a=p.parse_args()
    if not a.allow_read_requests:
        p.error('requires --allow-read-requests (CAN transmission of read requests only)')
    out=Path.home()/'ladrc_trials'/'can_config_read'/datetime.datetime.now(
        datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    out.mkdir(parents=True)
    print('SDO UPLOAD ONLY; no settings written; drive state unknown.',out,flush=True)
    data=dict(mode='sdo_upload_only', requests_sent=0, objects={}, responses=[], result='INCOMPLETE',
              drive_state='not_verified',git=subprocess.run(['git','rev-parse','HEAD'],
                cwd=Path(__file__).resolve().parent,capture_output=True,text=True).stdout.strip())
    try:
        before=counters('can0')
        with socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus:
            bus.bind(('can0',))
            bus.settimeout(.05)
            receive(bus,time.monotonic()+.5)
            for key,(name,_,expected) in OBJECTS.items():
                if a.status_only and key!=(0x6041,0):
                    continue
                packet=request(*key)
                if bus.send(packet)!=len(packet):
                    raise RuntimeError('partial SDO request')
                data['requests_sent']+=1
                answer=receive(bus,time.monotonic()+.35,key,data['responses'])
                if answer is None:
                    data['objects'][name]=dict(timeout=True)
                    raise RuntimeError('no response for '+name)
                data['objects'][name]=dict(index=hex(key[0]),sub=key[1],expected=expected,**answer)
                if expected is not None:
                    data['objects'][name]['matches']=answer.get('value')==expected
                if name=='statusword' and 'value' in answer:
                    data['reported_status_bit2']=bool(answer['value']&4)
            receive(bus,time.monotonic()+.2)
        after=counters('can0')
        data['counter_delta']={k:after[k]-v for k,v in before.items()}
        data['result']='CONFIG_READ_COMPLETE'
        if (data['counter_delta']['tx_packets']!=data['requests_sent'] or
            any(data['counter_delta'][k]!=0 for k in ('rx_dropped','rx_errors','tx_errors'))):
            data['result']='CONFIG_READ_REVIEW'
        data['mismatches']=[k for k,v in data['objects'].items()
                            if v.get('matches') is False or 'abort' in v or v.get('width_mismatch')]
        if data['mismatches']:
            data['result']='CONFIG_READ_REVIEW'
    except (RuntimeError,ValueError,OSError,KeyboardInterrupt) as exc:
        data['error']=repr(exc)
    s=json.dumps(data,indent=2)
    (out/'summary.json').write_text(s+'\n')
    print(s)
    if data['result']!='CONFIG_READ_COMPLETE':
        raise SystemExit(2)


if __name__=='__main__':
    main()
