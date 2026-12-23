"""Replay archived snapshots; applied command must come from the same interval."""
import json, csv, argparse
from pathlib import Path
from .core import Route, Observer, command


def main():
    p=argparse.ArgumentParser()
    p.add_argument('directory',type=Path)
    d=p.parse_args().directory
    c=json.loads((d/'meta.json').read_text())['cfg']
    if c['mode'] not in ('shadow','auto'):
        raise ValueError('need controller log')
    route=Route(c['shape'],c['vmax'],c['wmax'],c['side'])
    previous=None
    worst=0.
    with (d/'samples.csv').open() as f:
        for i,row in enumerate(csv.DictReader(f)):
            t=float(row['t'])
            pose=tuple(float(row[k]) for k in ('x','y','theta'))
            if i==0:
                if t!=0:
                    raise ValueError('missing start')
                obs=Observer(pose)
            else:
                if previous!=tuple(float(row[k]) for k in ('prevR','prevL')):
                    raise ValueError('command discontinuity')
                obs.advance(pose,previous,t-last)
            u=command(obs.z,pose[2],route.at(t))
            worst=max(worst,*(abs(a-float(row[k])) for a,k in zip(u,['rawR','rawL'])))
            prefix='limited' if c['mode']=='shadow' else 'applied'
            previous=tuple(float(row[prefix+k]) for k in 'RL')
            last=t
    if previous is None:
        raise ValueError('empty')
    print(i+1,'samples; max abs command residual [A]',worst)
    if worst>1e-8:
        raise ValueError('replay mismatch')
