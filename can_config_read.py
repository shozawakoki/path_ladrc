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
    (0x6041,0): ('statusword',4,None),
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

# Keep the original 20-object configuration query unchanged. The protection
# group is a separate, explicit query; widths follow ZLAC8015D V1.08 and V4 V1.02.
CONFIG_KEYS = tuple(OBJECTS)
SAFETY_OBJECTS = {
    (0x1009,0): ('hardware_version',2,None),
    (0x100a,0): ('software_version',2,None),
    (0x2000,0): ('communication_timeout_ms',2,None),
    (0x2003,0): ('digital_input_levels',2,None),
    (0x2030,1): ('digital_input_polarity',2,None),
    (0x2030,2): ('input_x0_function',2,None),
    (0x2030,3): ('input_x1_function',2,None),
    (0x2026,3): ('io_estop_processing_raw',2,None),
    (0x6085,1): ('quick_stop_left_ms',4,None),
    (0x6085,2): ('quick_stop_right_ms',4,None),
}
OBJECTS.update(SAFETY_OBJECTS)
SAFETY_KEYS = ((0x6041,0),(0x605a,0),*SAFETY_OBJECTS)


def safety_summary(objects):
    def value(name):
        return objects.get(name,{}).get('value')
    timeout=value('communication_timeout_ms')
    functions=[value('input_x0_function'),value('input_x1_function')]
    levels=value('digital_input_levels')
    polarity=value('digital_input_polarity')
    reasons=[]
    if timeout is None or not 0<timeout<=32767:
        reasons.append('nonzero_documented_watchdog_time_not_confirmed')
    if 9 not in functions:
        reasons.append('estop_function_not_confirmed')
    if any(value(OBJECTS[k][0]) is None for k in SAFETY_KEYS):
        reasons.append('some_objects_unverified')
    return dict(communication_timeout_ms=timeout,
                input_raw_bits=None if levels is None else [levels&1,(levels>>1)&1],
                input_polarity_raw_bits=None if polarity is None else [polarity&1,(polarity>>1)&1],
                estop_function_candidates=[f'X{i}' for i,v in enumerate(functions) if v==9],
                io_estop_processing_raw=value('io_estop_processing_raw'),
                quick_stop_ms=[value('quick_stop_left_ms'),value('quick_stop_right_ms')],
                review=reasons, protection_verified=False, drive_permission=False)


def request(index, sub):
    if (index,sub) not in OBJECTS:
        raise ValueError('object outside read allowlist')
    data=struct.pack('<BHB4x',0x40,index,sub)
    return FRAME.pack(0x601,8,data)


def status_words(value):
    """Decode each 16-bit half independently; axis order is firmware-dependent."""
    def decode(word):
        masked=word&0x6f
        if (word&0x4f)==0x40:
            state='switch_on_disabled'
        elif (word&0x4f)==0x00:
            state='not_ready'
        elif (word&0x4f)==0x08:
            state='fault'
        elif (word&0x4f)==0x0f:
            state='fault_reaction_active'
        else:
            state={0x21:'ready_to_switch_on',0x23:'switched_on',
                   0x27:'operation_enabled',0x07:'quick_stop_active'}.get(masked,'unknown')
        return dict(hex=f'0x{word:04x}',cia402_state=state,
                    bit2_operation_enabled=bool(word&4),bit3_fault=bool(word&8),
                    bit5_raw=bool(word&0x20),bit13=bool(word&0x2000))
    return dict(low16=decode(value&0xffff),high16=decode((value>>16)&0xffff),
                axis_order='unverified')


def status_review(answer):
    if not answer or 'words' not in answer:
        return 'statusword_unverified'
    halves=[answer['words'][k] for k in ('low16','high16')]
    if any(x['bit2_operation_enabled'] for x in halves):
        return 'reported_operation_enabled_or_quick_stop'
    if any(x['cia402_state'] not in ('switch_on_disabled','ready_to_switch_on','switched_on')
           for x in halves):
        return 'reported_state_requires_review'
    return None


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
    v=int.from_bytes(data[4:4+size],'little')
    if size!=OBJECTS[(index,sub)][1]:
        return dict(width_mismatch=True,expected_bytes=OBJECTS[(index,sub)][1],
                    reported_bytes=size,raw_hex=data.hex(' '),command=hex(data[0]),
                    reported_hex=f'0x{v:0{size*2}x}')
    answer=dict(value=v,hex=f'0x{v:0{size*2}x}',reported_bytes=size,raw_hex=data.hex(' '))
    if (index,sub)==(0x6041,0):
        answer['words']=status_words(v)
    return answer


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
    group=p.add_mutually_exclusive_group()
    group.add_argument('--status-only',action='store_true',help='read only 6041:00 once')
    group.add_argument('--safety-only',action='store_true',help='read watchdog, stop input and version settings only')
    a=p.parse_args()
    if not a.allow_read_requests:
        p.error('requires --allow-read-requests (CAN transmission of read requests only)')
    out=Path.home()/'ladrc_trials'/'can_config_read'/datetime.datetime.now(
        datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    out.mkdir(parents=True)
    print('SDO UPLOAD ONLY; no settings written; drive state unknown.',out,flush=True)
    keys=SAFETY_KEYS if a.safety_only else ((0x6041,0),) if a.status_only else CONFIG_KEYS
    data=dict(mode='sdo_upload_only', query='safety' if a.safety_only else 'status' if a.status_only else 'config',
              requests_sent=0, objects={}, responses=[], result='INCOMPLETE',
              drive_state='not_verified',git=subprocess.run(['git','rev-parse','HEAD'],
                cwd=Path(__file__).resolve().parent,capture_output=True,text=True).stdout.strip())
    try:
        before=counters('can0')
        with socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus:
            bus.bind(('can0',))
            bus.settimeout(.05)
            receive(bus,time.monotonic()+.5)
            for key in keys:
                name,_,expected=OBJECTS[key]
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
                if name=='statusword':
                    data['status_review']=status_review(answer)
            receive(bus,time.monotonic()+.2)
        after=counters('can0')
        data['counter_delta']={k:after[k]-v for k,v in before.items()}
        data['result']='CONFIG_READ_COMPLETE'
        if (data['counter_delta']['tx_packets']!=data['requests_sent'] or
            any(data['counter_delta'][k]!=0 for k in ('rx_dropped','rx_errors','tx_errors'))):
            data['result']='CONFIG_READ_REVIEW'
        data['mismatches']=[k for k,v in data['objects'].items()
                            if v.get('matches') is False or 'abort' in v or v.get('width_mismatch')]
        if data['mismatches'] or data.get('status_review'):
            data['result']='CONFIG_READ_REVIEW'
    except (RuntimeError,ValueError,OSError,KeyboardInterrupt) as exc:
        data['error']=repr(exc)
    if a.safety_only:
        data['safety_settings']=safety_summary(data['objects'])
        # Even complete readback cannot show the actual protective action.
        if data['result']=='CONFIG_READ_COMPLETE':
            data['result']='CONFIG_READ_REVIEW'
    s=json.dumps(data,indent=2)
    (out/'summary.json').write_text(s+'\n')
    print(s)
    if data['result']!='CONFIG_READ_COMPLETE':
        raise SystemExit(2)


if __name__=='__main__':
    main()
