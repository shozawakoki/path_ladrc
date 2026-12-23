import sys, csv, pathlib
from path_ladrc.core import *

for key,name in zip(['L0','Q0','C0'],['straight','square','circle']):
    route=Route(name)
    maxima=[0.]*4
    previous=None
    with open(pathlib.Path(sys.argv[1])/key/'timeseries.csv') as file:
        for i,row in enumerate(csv.DictReader(file)):
            d={k:float(v) for k,v in row.items()}
            t=d['time']
            assert abs(t-i*H)<1e-9
            ref=route.at(t)
            pose=d['x'],d['y'],d['theta']
            if previous is None:
                obs=Observer(pose)
            else:
                obs.advance(pose,previous,H)
            z=tuple(d[k] for k in 'z1x z1y z2x z2y z3x z3y'.split())
            previous=d['I_R'],d['I_L']
            raw=d['I_R_cmd'],d['I_L_cmd']
            def err(a,b):
                return max(abs(x-y) for x,y in zip(a,b))
            errors=[max(abs(d[k]-v) for k,v in ref._asdict().items()),
                    err(command(z,pose[2],ref),raw),err(obs.z,z),
                    err(command(obs.z,pose[2],ref),raw)]
            maxima=list(map(max,maxima,errors))
    print(key,i+1,route.T,'ref / algebra[A] / ESO[mixed] / replay[A]',*maxima)
    assert i==route.steps+1000 and max(maxima[:2])<1e-9
