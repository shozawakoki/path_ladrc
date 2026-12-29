"""One indoor line. No GNSS, /cmd_vel, ros2_control or velocity controller."""
import argparse, csv, datetime, fcntl, json, math, signal, socket, struct, threading, time
from pathlib import Path
from path_ladrc.core import Route, Observer, command, velocity, point, R, H, Target
from path_ladrc.storage import revision
from wheel_current_trial import Trial, current_packet, status_enabled, slew_codes, counters, save_csv
from can_config_read import request, parse_response
from indoor_check import yaw

ROUTE=Route('straight',.10,1.,.30)
END=ROUTE.T+5.
TOPIC='/imu/spresense/inityaw'
HEADER=','.join(['t','dt',*Target._fields,'x','y','theta','v','omega','xp','yp',
                 'z1x','z1y','z2x','z2y','z3x','z3y','qR','qL','posR','posL',
                 'prev_R_A','prev_L_A','raw_R_A','raw_L_A','limited_R_A','limited_L_A',
                 'meas_R_A','meas_L_A','imu_age','velocity_age','current_age','position_age'])


class Line:
    def __init__(self, *, direct_8a=False, one_meter=False):
        self.route=Route('straight',.10,1.,1.) if one_meter else ROUTE
        self.end=self.route.T+5.
        self.terminal=None
        self.direct_8a=direct_8a
        self.cap=8. if direct_8a else .5
        self.slew=None if direct_8a else 2.
        self.last=None
        self.x=self.y=self.h=0.
        self.codes=(0,0)
        self.rows=[]
        self.saturated=0.

    def quantize(self,raw,dt):
        if len(raw)!=2 or not all(map(math.isfinite,raw)):
            raise ValueError('invalid command')
        clipped=tuple(max(-self.cap,min(self.cap,v)) for v in raw)
        if self.direct_8a:
            return tuple(round(1000*v) for v in clipped)
        return slew_codes(self.codes,clipped,dt)

    def packet(self,codes):
        if not self.direct_8a:
            return current_packet(codes)
        r,l=codes
        if any(type(v) is not int or abs(v)>8000 for v in (r,l)):
            raise ValueError('outside indoor current limit')
        from can_observe import FRAME
        return FRAME.pack(0x201,4,struct.pack('<hh',-l,r))

    def tick(self,t,pos,q,angle,current=(None,None),ages=(None,)*4,guard=True):
        if not all(map(math.isfinite,(t,*pos,*q,angle))):
            raise ValueError('nonfinite observation')
        if self.last is None:
            if t!=0: raise ValueError('invalid start')
            self.zero=angle
            self.obs=Observer((0.,0.,0.))
            dt=0.
        else:
            dt=t-self.last
            if not 0<dt<=.020: raise ValueError('cycle gap')
            h=math.remainder(angle-self.zero,math.tau)
            dh=math.remainder(h-self.h,math.tau)
            ds=R*sum(a-b for a,b in zip(pos,self.pos))/2
            if abs(ds)>.025 or abs(dh)>.05: raise ValueError('pose jump')
            self.x+=ds*math.cos(self.h+.5*dh)
            self.y+=ds*math.sin(self.h+.5*dh)
            self.h=h
        self.last,self.pos=t,pos
        pose=self.x,self.y,self.h
        prev=tuple(v*.001 for v in self.codes)
        if dt: self.obs.advance(pose,prev,dt)
        ref=self.route.at(t)
        raw=command(self.obs.z,self.h,ref)
        if not all(map(math.isfinite,raw)): raise ValueError('invalid command')
        self.saturated=self.saturated+dt if max(map(abs,raw))>=self.cap else 0.
        codes=self.quantize(raw,dt or H)
        v,w=velocity(*q)
        if guard:
            if abs(self.h)>.15 or abs(self.y)>.04 or abs(self.x-ref.x_ref)>.06:
                raise RuntimeError('tracking deviation')
            if abs(v)>.18 or abs(w)>.5 or v<-.04:
                raise RuntimeError('unexpected velocity')
            if self.saturated>.25: raise RuntimeError('sustained saturation')
        self.rows.append((t,dt,*ref,*pose,v,w,*point(pose),*self.obs.z,*q,*pos,*prev,*raw,
                          *(c*.001 for c in codes),*current,*ages))
        self.codes=codes
        return codes


def simulate(line):
    q=pos=0.
    for k in range(round(line.end/H)+1):
        codes=line.tick(k*H,(pos,pos),(q,q),0.)
        a=18*codes[0]*.001
        pos+=H*(q+.5*H*a)
        q+=H*a


def replay(line,src):
    def read(name):
        with (src/(name+'.csv')).open() as f:
            rows=list(csv.DictReader(f))
        stamps=[int(r['stamp_ns']) for r in rows]
        if not rows or any(not 0<b-a<=30000000 for a,b in zip(stamps,stamps[1:])):
            raise ValueError('timing '+name)
        return rows
    joints,imu=read('joint'),read('imu')
    j=0
    start=None
    for r in joints:
        ns=int(r['stamp_ns'])
        if ns<int(imu[0]['stamp_ns']): continue
        while j+1<len(imu) and int(imu[j+1]['stamp_ns'])<=ns: j+=1
        age=(ns-int(imu[j]['stamp_ns']))*1e-9
        if age>.03: raise ValueError('IMU gap')
        if start is None: start=ns
        t=(ns-start)*1e-9
        line.tick(t,tuple(float(r['pos'+s]) for s in 'RL'),tuple(float(r['q'+s]) for s in 'RL'),
                  float(imu[j]['theta']),ages=(age,None,None,None),guard=False)
        if t>=line.end: return
    raise ValueError('short replay')


class Imu:
    def __init__(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu as Message
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('indoor_line_imu')
        self.latest=self.error=None
        self.history=[]
        def callback(m):
            try:
                ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
                now=time.monotonic()
                lag=(self.node.get_clock().now().nanoseconds-ns)*1e-9
                h=yaw(m.orientation)
                if not math.isfinite(h) or not 0<=lag<=.03 or (self.latest and ns<=self.latest[0]):
                    raise ValueError('IMU timestamp or orientation')
                self.latest=(ns,now,lag,h)
                self.history.append(self.latest)
            except Exception as e:
                self.error=str(e)
        self.node.create_subscription(Message,TOPIC,callback,qos_profile_sensor_data)
        def check_source():
            if self.node.count_publishers(TOPIC)!=1: self.error='IMU publisher count'
        self.node.create_timer(.25,lambda: check_source() if self.latest else None)
        self.rclpy=rclpy
        self.thread=threading.Thread(target=rclpy.spin,args=(self.node,),daemon=True)
        self.thread.start()

    def get(self):
        v=self.latest
        if self.error or not v or not self.thread.is_alive(): raise RuntimeError(self.error or 'IMU missing')
        age=time.monotonic()-v[1]+v[2]
        if age>.03: raise RuntimeError('stale IMU')
        return v[3],age


class Drive(Trial):
    pending=None
    def recv(self,deadline,response=False,cleanup=False):
        raw=super().recv(deadline,response or bool(self.pending),cleanup)
        if raw and self.pending and not cleanup:
            key,stamp=self.pending
            self.pending=None
            obj=parse_response(raw,*key)
            if time.monotonic()-stamp>.03 or 'value' not in obj:
                raise RuntimeError('monitor response')
            if key[0]==0x2003 and obj['value']&1: raise RuntimeError('X0 active')
            if key[0]==0x6041 and not status_enabled(obj): raise RuntimeError('drive state')
            return None
        return raw

    def follow(self,line,imu,armed):
        imu.get()
        if armed:
            if self.read((0x2003,0))['value']&1: raise RuntimeError('X0 active')
            self.owned=self.driving=True
            self.send(current_packet((0,0)))
            for word in (6,7,15):
                imu.get()
                self.fresh(time.monotonic(),True)
                if self.read((0x2003,0))['value']&1: raise RuntimeError('X0 active')
                self.control(word)
            if not status_enabled(self.read((0x6041,0))): raise RuntimeError('not enabled')
            self.wait(time.monotonic()+.1)
        self.fresh(time.monotonic(),True)
        if armed and self.read((0x2003,0))['value']&1: raise RuntimeError('X0 active')
        t0=time.monotonic()
        self.start=t0-self.origin
        due=t0
        poll=0
        while True:
            self.wait(due)
            h,age=imu.get()
            now=time.monotonic()
            t=now-t0 if line.rows else 0.
            self.fresh(now,not armed)
            if self.pending and now-self.pending[1]>.03: raise RuntimeError('SDO stale')
            data=self.data
            codes=line.tick(t,data['position'][1],data['velocity'][1],h,data['current'][1],
                            (age,*(now-data[k][0] for k in ('velocity','current','position'))),guard=armed)
            if armed:
                if time.monotonic()-now>.005:
                    line.rows.pop()
                    raise RuntimeError('late calculation')
                if t>=line.end:
                    row=dict(zip(HEADER.split(','),line.rows.pop()))
                    line.terminal={k:row[k] for k in ('t','x','y','v','omega')}
                    break
                try:
                    self.send(line.packet(codes))
                except BaseException:
                    line.rows.pop()
                    raise
                if not self.pending and t>=poll*.02 and t<line.end-.05:
                    key=(0x2003 if poll%2==0 else 0x6041,0)
                    self.pending=(key,now)
                    self.send(request(*key))
                    poll+=1
            if t>=line.end: break
            due+=H
            if due<=now: due=now+H


def live(line,armed,out,info):
    imu=Imu()
    try:
        session(line,armed,out,info,imu)
    finally:
        imu.rclpy.shutdown()
        imu.thread.join(timeout=2)
        imu.node.destroy_node()


def session(line,armed,out,info,imu):
    deadline=time.monotonic()+10
    while not imu.latest and time.monotonic()<deadline: time.sleep(.05)
    imu.get()
    if imu.node.count_publishers(TOPIC)!=1: raise RuntimeError('IMU publisher count')
    with open('/tmp/path_ladrc_wheel_current.lock','a') as lock, socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        bus.setsockopt(socket.SOL_CAN_RAW,2,struct.pack('=I',0x1fffffff))
        bus.bind(('can0',))
        bus.setblocking(False)
        d=Drive(bus)
        before=counters('can0')
        try:
            if armed: d.preflight()
            else: d.wait(time.monotonic()+.5)
            if counters('can0')['tx_packets']-before['tx_packets']!=len(d.tx):
                raise RuntimeError('CAN TX count')
            d.follow(line,imu,armed)
        finally:
            signal.signal(signal.SIGINT,signal.SIG_IGN)
            signal.signal(signal.SIGTERM,signal.SIG_IGN)
            d.pending=None
            d.stop()
            info.update(stop=d.stop_report,objects=d.objects,control_start_elapsed=getattr(d,'start',None),
                        origin_monotonic=d.origin,tx_frames=len(d.tx))
            save_csv(out/'frames.csv','t,id,payload,kind,R,L',d.rx)
            save_csv(out/'tx.csv','t,frame',d.tx)
            save_csv(out/'imu.csv','stamp_ns,mono,lag,theta',imu.history.copy())
            delta={k:v-before[k] for k,v in counters('can0').items()}
            info['counter_delta']=delta
        if delta['tx_packets']!=len(d.tx) or any(delta[k] for k in ('rx_errors','tx_errors','rx_dropped')):
            raise RuntimeError('CAN counters')
        if armed and not all(d.stop_report.get(k) for k in ('zero_sent','disable_ack','stationary_observed','operation_disabled_reported')):
            raise RuntimeError('stop unverified')


def main():
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    modes=p.add_mutually_exclusive_group()
    modes.add_argument('--replay',type=Path)
    modes.add_argument('--shadow',action='store_true')
    modes.add_argument('--arm',action='store_true')
    p.add_argument('--direct-8a',action='store_true',help='indoor only: +/-8 A with no software slew limit')
    p.add_argument('--one-meter',action='store_true',help='1 m straight at 0.10 m/s')
    p.add_argument('--trial',type=int,default=1)
    a=p.parse_args()
    if a.trial<1: p.error('trial')
    mode='auto' if a.arm else 'shadow' if a.shadow else 'replay' if a.replay else 'simulation'
    line=Line(direct_8a=a.direct_8a,one_meter=a.one_meter)
    token=('LINE100' if a.one_meter else 'LINE30')+('-8A' if a.direct_8a else '')
    print(f'Limit +/-{line.cap} A, slew {line.slew if line.slew is not None else "OFF"}',flush=True)
    if a.arm and input(f'Ground motion {line.route.side:.2f} m. Clear path, sole CAN writer, stop operator ready? Type {token}: ')!=token:
        raise SystemExit('cancelled')
    out=Path.home()/'ladrc_trials/indoor_line'/mode/(f'{a.trial:03d}_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    out.mkdir(parents=True)
    print(mode,out,flush=True)
    info=dict(mode=mode,T=line.route.T,hold=5,cap_A=line.cap,slew=line.slew,direct_8a=a.direct_8a,vmax=.1,side=line.route.side,source=str(a.replay),
              git=revision(Path(__file__).resolve().parent),result='ABORTED')
    def abort(*_): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,abort)
    try:
        if a.replay: replay(line,a.replay)
        elif a.shadow or a.arm: live(line,a.arm,out,info)
        else: simulate(line)
        info['result']='COMPLETE'
    except (Exception,KeyboardInterrupt) as exc:
        info['reason']=repr(exc)
    finally:
        info['terminal_observation']=line.terminal
        save_csv(out/'samples.csv',HEADER,line.rows)
        if line.rows:
            info.update(ticks=len(line.rows),end_pose=[line.x,line.y,line.h],
                        max_dt_ms=max(r[1] for r in line.rows)*1000,
                        peak_limited_A=max(max(abs(r[-8]),abs(r[-7])) for r in line.rows))
        (out/'summary.json').write_text(json.dumps(info,indent=2))
        print(json.dumps(info,indent=2))
    if info['result']!='COMPLETE': raise SystemExit(2)


if __name__=='__main__': main()
