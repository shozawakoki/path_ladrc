"""Build a ROS-free current replay from a completed stationary axle shadow trial."""
import argparse
import csv
import datetime
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile

from path_ladrc.core import Observer, Route, command, limit

ROOT = Path(__file__).resolve().parent
BENCH = ROOT/'integration'/'bench'
FLAGS = ['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',
         '-I'+str(BENCH.parent),'-I'+str(BENCH)]


def code(v):
    return int(math.copysign(math.floor(abs(v)*1000+.5),v))


def prepare(src, dest):
    meta=json.loads((src/'meta.json').read_text())
    status=json.loads((src/'status.json').read_text())
    cfg=meta['cfg']
    if (status.get('complete') is not True or status.get('log_error') or
            status.get('reason')!='complete' or cfg['mode']!='shadow' or
            cfg['permit'] is not False or cfg['site']!='online_axle' or
            json.loads((src/'summary.json').read_text())['axle_input_verified'] is not True):
        raise ValueError('need completed no-drive axle trial')
    route=Route(cfg['shape'],cfg['vmax'],cfg['wmax'],cfg['side'])
    ack=(0.,0.)
    expected=[]
    stamps={}
    last=None
    with (src/'samples.csv').open() as file, dest.open('x') as trace:
        for row in csv.DictReader(file):
            vals=[float(row[k]) for k in 't dt ekf_age joint_age x y theta qR qL'.split()]
            t,dt,age,jage,x,y,h,r,l=vals
            if (not all(map(math.isfinite,vals)) or row['mode']!='shadow' or
                    not 0<=age<=.30 or not 0<=jage<=.03 or
                    abs(.032*(r+l))>.02 or abs(.064*(r-l)/.354)>.05):
                raise ValueError('stationary replay inputs invalid')
            # Ages are ROS-clock differences. Anchor each distinct source stamp
            # once on the monotonic axis, never refresh a repeated observation.
            def mapped_age(key,age_s):
                stamp=int(row['ros_ns'])-round(age_s*1e9)
                if key not in stamps or stamp>stamps[key][0]:
                    stamps[key]=(stamp,t-age_s)
                elif stamp<stamps[key][0]:
                    raise ValueError('source time reversed')
                return t-stamps[key][1]
            age=mapped_age('ekf',age)
            jage=mapped_age('joint',jage)
            pose=(x,y,h)
            if last is None:
                if t!=0 or dt!=0:
                    raise ValueError('start')
                obs=Observer(pose)
            else:
                if not 0<t-last<=.025 or abs(t-last-dt)>1.e-9:
                    raise ValueError('clock')
                obs.advance(pose,ack,dt)
            target=route.at(t)
            raw=command(obs.z,h,target)
            limited=limit(raw,ack,.5,2.,dt or .005)
            step=math.floor(2000*(dt or .005)+1.e-9)
            prev=ack
            ack=tuple(.001*max(-500,code(p)-step,min(500,code(p)+step,code(u)))
                      for p,u in zip(prev,limited))
            print(t,age,jage,x,y,h,r,l,*target[5:],*raw,*ack,file=trace)
            expected.append((*prev,*raw,*limited,-code(ack[1]),code(ack[0]),*ack,*obs.z))
            last=t
    if (last is None or not route.T+5-1e-10<=last<=route.T+5.025 or
            len(expected)!=json.loads((src/'summary.json').read_text())['ticks']):
        raise ValueError('incomplete trace')
    return expected


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('trial',type=Path)
    p.add_argument('--root',type=Path,default=Path.home()/'ladrc_trials'/'indoor_current')
    a=p.parse_args()
    out=a.root.resolve()/datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    out.mkdir(parents=True)
    trace=out/'input.pending'
    expected=prepare(a.trial,trace)
    with tempfile.TemporaryDirectory() as tmp:
        exe=Path(tmp)/'replay'
        subprocess.run(FLAGS+[BENCH/'offline.cpp','-o',exe],check=True)
        with (out/'memory.csv').open('x') as stream:
            subprocess.run([exe,trace],stdout=stream,check=True)
    worst=[0.]*16
    with (out/'memory.csv').open() as file:
        rows=list(csv.reader(file))[1:]
        if len(rows)!=len(expected):
            raise ValueError('missing output')
        for n,(row,ref) in enumerate(zip(rows,expected),1):
            if len(row)!=18 or int(row[0])!=n:
                raise ValueError('sequence')
            for i,(v,w) in enumerate(zip(row[2:],ref)):
                err=abs(float(v)-w)
                if not err<=1.e-8:
                    raise ValueError((n,i,err))
                worst[i]=max(worst[i],err)
    version=subprocess.run(['git','rev-parse','HEAD'],cwd=ROOT,text=True,capture_output=True)
    result=dict(mode='memory_only',drive_enabled=False,source=str(a.trial.resolve()),
                samples_sha256=hashlib.sha256((a.trial/'samples.csv').read_bytes()).hexdigest(),
                git=version.stdout.strip() or None,ticks=len(rows),
                max_raw_residual_A=max(worst[2:4]),max_eso_residual=max(worst[10:]),
                max_code_error=max(worst[6:8]),max_ack_residual_A=max(worst[8:10]),
                peak_sim_A=max(abs(x) for r in expected for x in r[8:10]),
                cap_ticks=sum(max(map(abs,r[8:10]))>=.5 for r in expected),
                stop='memory_latched')
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    trace.rename(out/'trace.txt')
    print(json.dumps(result,indent=2))
    print('PASS NO DRIVE',out)


if __name__=='__main__':
    main()
