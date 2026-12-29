"""Single-owner, bounded, lifted-wheel current trial. Default: offline only."""
import argparse
import csv
import datetime
import fcntl
import json
import math
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import time

from can_observe import FRAME, decode, counters
from can_config_read import CONFIG_KEYS, OBJECTS, request, parse_response
from can_feedback import Feedback

PERIOD = .005
MAX_A = .5                 # bench-only, distinct from the unchanged 8 A design cap
SLEW = 2.0                 # bench-only ramp
MAX_SPEED = .30 / .064      # lifted-wheel test limit, more conservative than 2 m/s
REST_SPEED = .02 / .064
MAX_GAP = .020
AGE = {'velocity': .030, 'current': .030, 'position': .120}
ROUTES = {'right': (1, 0), 'left': (0, 1), 'both': (1, 1), 'spin': (1, -1)}
READ_KEYS = (*CONFIG_KEYS, (0x2000,0), (0x2003,0), (0x2030,1),
             (0x2030,2), (0x2030,3), (0x2026,3), (0x6085,1), (0x6085,2))


def validate(amps, hold):
    if not math.isfinite(amps) or not .05 <= amps <= MAX_A:
        raise ValueError('amps must be 0.05..0.50 A')
    if not math.isfinite(hold) or not .1 <= hold <= .5:
        raise ValueError('hold must be 0.1..0.5 s')


def profile(t, amps, hold, route, sign):
    ramp = amps / SLEW
    value = min(amps, max(0., t*SLEW), max(0., (2*ramp+hold-t)*SLEW))
    return tuple(sign*d*value for d in ROUTES[route])


def slew_codes(previous, wanted, dt):
    if not 0 < dt <= MAX_GAP or any(not math.isfinite(v) or abs(v)>MAX_A+1e-12 for v in wanted):
        raise ValueError('invalid cycle or current')
    step = int(SLEW*dt*1000+1e-9)
    return tuple(max(-500, min(500, max(old-step, min(old+step, round(new*1000)))))
                 for old,new in zip(previous,wanted))


def current_packet(codes):
    r,l = codes
    if any(type(x) is not int or abs(x)>500 for x in codes):
        raise ValueError('outside bench current limit')
    return FRAME.pack(0x201,4,struct.pack('<hh',-l,r))


def control_packet(value):
    # Existing driver's CiA402 activation/deactivation sequence only.
    if value not in (6,7,15):
        raise ValueError('unsupported controlword')
    return FRAME.pack(0x601,8,struct.pack('<BHBH2x',0x2b,0x6040,0,value))


def status_enabled(obj):
    return all(obj['words'][k]['cia402_state']=='operation_enabled'
               for k in ('low16','high16'))


def check_configuration(objects):
    for key in READ_KEYS:
        name,_,expected=OBJECTS[key]
        answer=objects.get(name,{})
        if 'value' not in answer or (expected is not None and answer['value']!=expected):
            raise RuntimeError('configuration mismatch: '+name)
    fixed = {'digital_input_polarity':0,'input_x0_function':9,'input_x1_function':0,
             'io_estop_processing_raw':0,'quick_stop_left_ms':10,'quick_stop_right_ms':10}
    for k,v in fixed.items():
        if objects[k]['value']!=v:
            raise RuntimeError('changed stop configuration: '+k)
    if objects['digital_input_levels']['value']&1:
        raise RuntimeError('X0 indicates E-stop pressed')
    possible={'operation_enabled','switch_on_disabled','ready_to_switch_on','switched_on'}
    if any(w['cia402_state'] not in possible or w['bit3_fault']
           for k,w in objects['statusword']['words'].items() if k in ('low16','high16')):
        raise RuntimeError('driver state requires review')


class Trial:
    max_speed = MAX_SPEED
    def __init__(self, bus):
        self.bus=bus
        self.origin=time.monotonic()
        self.feedback=Feedback()
        self.data={}
        self.rx=[]
        self.tx=[]
        self.samples=[]
        self.owned=False
        self.driving=False
        self.objects={}
        self.stop_report={}

    def send(self, raw):
        if self.bus.send(raw)!=len(raw):
            raise RuntimeError('CAN send failed')
        self.tx.append((time.monotonic()-self.origin,raw.hex(' ')))

    def recv(self, deadline, response=False, cleanup=False):
        remaining=deadline-time.monotonic()
        if remaining<=0 or not select.select([self.bus],[],[],remaining)[0]:
            return None
        raw=self.bus.recv(72)
        now=time.monotonic()
        ident,payload,kind,r,l=decode(raw)
        self.rx.append((now-self.origin,ident,payload,kind,r,l))
        if not cleanup and (kind in ('control_candidate','unexpected_dlc','flagged') or
                            (ident==0x581 and not response)):
            raise RuntimeError('unexpected CAN traffic: '+hex(ident))
        if len(self.rx)>50000:
            raise RuntimeError('capture limit')
        if kind in AGE:
            value,_=self.feedback.feed(kind,r,l,int(now*1e9))
            self.data[kind]=(now,value)
            if self.driving and not cleanup:
                if kind=='velocity' and max(map(abs,value))>=self.max_speed:
                    raise RuntimeError('bench overspeed')
                if kind=='current' and max(map(abs,value))>=8:
                    raise RuntimeError('current limit reached')
        if ident==0x581 and response:
            return raw
        return None

    def wait(self, deadline, cleanup=False):
        while time.monotonic()<deadline:
            self.recv(deadline,cleanup=cleanup)

    def reply(self, cleanup=False):
        deadline=time.monotonic()+.35
        while time.monotonic()<deadline:
            raw=self.recv(deadline,response=True,cleanup=cleanup)
            if raw is not None:
                return raw
        raise RuntimeError('SDO response timeout')

    def read(self,key,cleanup=False):
        self.send(request(*key))
        obj=parse_response(self.reply(cleanup),*key)
        if obj is None or 'value' not in obj:
            raise RuntimeError('SDO read error '+str(key))
        return obj

    def control(self,value,cleanup=False):
        self.send(control_packet(value))
        ident,dlc,data=FRAME.unpack(self.reply(cleanup))
        if ident!=0x581 or dlc!=8 or data[:4]!=bytes.fromhex('60 40 60 00'):
            raise RuntimeError('controlword response not acknowledged')

    def fresh(self, now, stationary=False):
        for kind,limit in AGE.items():
            if kind not in self.data or not 0<=now-self.data[kind][0]<=limit:
                raise RuntimeError(kind+' feedback stale')
        if max(map(abs,self.data['velocity'][1])) >= (REST_SPEED if stationary else self.max_speed):
            raise RuntimeError('wheel speed outside test limit')
        if max(map(abs,self.data['current'][1]))>=8:
            raise RuntimeError('actual current outside limit')

    def preflight(self):
        self.wait(time.monotonic()+.5)
        for key in READ_KEYS:
            self.objects[OBJECTS[key][0]]=self.read(key)
        check_configuration(self.objects)
        self.fresh(time.monotonic(),stationary=True)
        # Status and X0 were read only. Ownership is granted by the operator,
        # not inferred from CAN silence. No existing configuration is written.

    def run(self,a):
        self.owned=True
        self.driving=True
        self.send(current_packet((0,0)))
        # Explicit --arm only. Follow the reviewed driver's controlword sequence.
        for word in (6,7,15):
            self.fresh(time.monotonic(),stationary=True)
            self.control(word)
        if not status_enabled(self.read((0x6041,0))):
            raise RuntimeError('enable not acknowledged by statusword')
        if self.read((0x2003,0))['value']&1:
            raise RuntimeError('E-stop active before pulse')
        self.wait(time.monotonic()+.1)
        self.fresh(time.monotonic(),stationary=True)
        self.driving=True
        t0=time.monotonic()
        last=t0
        deadline=t0+PERIOD
        previous=(0,0)
        total=2*a.amps/SLEW+a.hold
        while True:
            self.wait(deadline)
            now=time.monotonic()
            dt=now-last
            self.fresh(now)
            wanted=profile(now-t0,a.amps,a.hold,a.wheel,a.sign)
            codes=slew_codes(previous,wanted,dt)
            self.send(current_packet(codes))
            last=now
            vals=[self.data[k] for k in AGE]
            self.samples.append((now-t0,dt,*wanted,*(v*.001 for v in codes),
                                 *(now-t for t,_ in vals),*(v for _,pair in vals for v in pair)))
            previous=codes
            if now-t0>=total and codes==(0,0):
                break
            if now-t0>total+.3:
                raise RuntimeError('pulse duration exceeded')
            deadline+=PERIOD
            if deadline<now:  # never catch up with burst current commands
                deadline=now+PERIOD

    def stop(self):
        self.driving=False
        if not self.owned:
            return
        # Same zero then disable sequence as existing driver. Attempt both
        # even if one fails. No automatic re-enable or retry of a pulse.
        result={'zero_sent':False,'disable_ack':False,'stationary_observed':False}
        try:
            self.send(current_packet((0,0)))
            result['zero_sent']=True
        except Exception as e:
            result['zero_error']=repr(e)
        try:
            self.wait(time.monotonic()+.020,cleanup=True)
            self.control(6,cleanup=True)
            result['disable_ack']=True
        except Exception as e:
            result['disable_error']=repr(e)
        try:
            self.wait(time.monotonic()+.5,cleanup=True)
            result['statusword']=self.read((0x6041,0),cleanup=True)
            result['stationary_observed']=max(map(abs,self.data['velocity'][1]))<REST_SPEED and time.monotonic()-self.data['velocity'][0]<=AGE['velocity']
            result['operation_disabled_reported']=all(result['statusword']['words'][k]['cia402_state'] in ('ready_to_switch_on','switch_on_disabled') for k in ('low16','high16'))
        except Exception as e:
            result['verification_error']=repr(e)
        self.stop_report=result
        self.owned=False


def save_csv(path, header, rows):
    with path.open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(header.split(','))
        w.writerows(rows)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--wheel',choices=ROUTES,default='right')
    p.add_argument('--direction',choices=['positive','negative'],default='positive')
    p.add_argument('--amps',type=float,default=.2)
    p.add_argument('--hold',type=float,default=.5)
    p.add_argument('--trial',type=int,default=1)
    p.add_argument('--arm',action='store_true',help='allow physical wheel rotation')
    a=p.parse_args()
    try:
        validate(a.amps,a.hold)
        if a.trial<1: raise ValueError('trial must be positive')
    except ValueError as e:
        p.error(str(e))
    a.sign=1 if a.direction=='positive' else -1
    if not a.arm:
        print(json.dumps(dict(mode='offline_only',can_tx=0,drive_enabled=False,
                              wheel=a.wheel,direction=a.direction,amps=a.amps,hold_s=a.hold,
                              nominal_pulse_s=2*a.amps/SLEW+a.hold),indent=2))
        return
    if input('Wheels lifted and fixed, area clear, independent stop verified, all other CAN writers OFF? Type LIFTED to arm: ')!='LIFTED':
        raise SystemExit('Not armed. No CAN access.')
    out=Path.home()/'ladrc_trials'/'wheel_current'/a.wheel/a.direction/(
        f'trial_{a.trial:03d}_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    out.mkdir(parents=True)
    report=dict(mode='lifted_wheel_only',operator_confirmation='LIFTED',args=vars(a),
                independent_stop_basis='operator reported prior physical communication loss stop test',
                result='INCOMPLETE',git=subprocess.run(['git','rev-parse','HEAD'],cwd=Path(__file__).resolve().parent,capture_output=True,text=True).stdout.strip())
    trial=None
    print('TRIAL',out,flush=True)
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt)
    try:
        # Held for the entire trial, only excludes other instances of this tool.
        with open('/tmp/path_ladrc_wheel_current.lock','a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            with socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus:
                bus.setsockopt(socket.SOL_CAN_RAW,getattr(socket,'CAN_RAW_ERR_FILTER',2),struct.pack('=I',0x1fffffff))
                bus.bind(('can0',))
                bus.setblocking(False)
                before=counters('can0')
                trial=Trial(bus)
                try:
                    trial.preflight()
                    delta=counters('can0')
                    if delta['tx_packets']-before['tx_packets']!=len(trial.tx):
                        raise RuntimeError('other CAN transmitter or pending sends')
                    trial.run(a)
                    report['result']='PULSE_COMPLETE'
                finally:
                    # Physical E-stop is independent; do not interrupt the
                    # short bounded cleanup with repeated terminal signals.
                    signal.signal(signal.SIGINT,signal.SIG_IGN)
                    signal.signal(signal.SIGTERM,signal.SIG_IGN)
                    trial.stop()
                    after=counters('can0')
                    report['counter_delta']={k:after[k]-v for k,v in before.items()}
    except (OSError,RuntimeError,ValueError,KeyboardInterrupt,KeyError) as e:
        report['error']=repr(e)
        report['result']='ABORTED'
    finally:
        if trial is not None:
            report.update(objects=trial.objects,stop=trial.stop_report,tx_requests=len(trial.tx),ticks=len(trial.samples))
            if report['result']=='PULSE_COMPLETE':
                s=trial.stop_report
                delta=report.get('counter_delta',{})
                if not all(s.get(k) for k in ('zero_sent','disable_ack','stationary_observed','operation_disabled_reported')) or delta.get('tx_packets')!=len(trial.tx) or any(delta.get(k)!=0 for k in ('rx_errors','tx_errors','rx_dropped')):
                    report['result']='STOP_OR_BUS_REVIEW'
            save_csv(out/'samples.csv','t_s,dt_s,target_R_A,target_L_A,sent_R_A,sent_L_A,velocity_age_s,current_age_s,position_age_s,qR_rad_s,qL_rad_s,meas_R_A,meas_L_A,pos_R_rad,pos_L_rad',trial.samples)
            # Compute summaries by actual schema indices.
            if trial.samples:
                report['peak_abs_current_A']=[max(abs(r[i]) for r in trial.samples) for i in (11,12)]
                report['peak_abs_speed_rad_s']=[max(abs(r[i]) for r in trial.samples) for i in (9,10)]
            save_csv(out/'frames.csv','rx_elapsed_s,id_decimal,payload_hex,kind,R,L',trial.rx)
            save_csv(out/'tx.csv','elapsed_s,frame_hex',trial.tx)
        (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    if report['result']!='PULSE_COMPLETE':
        raise SystemExit(2)


if __name__=='__main__':
    main()
