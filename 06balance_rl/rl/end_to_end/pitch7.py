"""Proprioceptive features in the loaded extension phase."""
import numpy as np
from drive import R, ROOT
from functools import lru_cache
import json

ARTIFACT = ROOT/'runs/pitch7.json'

def features(s):
    d,p = s.p.d,s.p
    q = d.qpos[p.qp].reshape(2,3).mean(0)
    v = d.qvel[p.qv].reshape(2,3).mean(0)
    return np.array([d.xmat[p.base,6],d.sensor('chassis_gyro').data[1],
                     q[0],q[2],v[0],v[2],v[1]*R-s.jump_speed,
                     s.op.height,s.jump_speed,s.stroke.prefix])


@lru_cache(None)
def gains():
    return json.loads(ARTIFACT.read_bytes())


def trim(s):
    row = gains()[f'{s.mode}:{s.stroke.prefix}']
    return float(np.clip(np.dot(features(s)-row['mean'], row['coef'])+row['offset'],-3.2,3.2))


def identify():
    b=dict(np.load(ROOT/'runs/pitch7_samples.npz'))
    lib={}
    for m in range(3):
        for n in sorted(set(b['x'][b['mode']==m,-1])):
            mask=(b['mode']==m)&(b['x'][:,-1]==n)
            x,p,y=[b[f][mask] for f in ('x','post','goal')]
            # Match projected pitch at touchdown using the local response to
            # a bounded change in wheel rate, identified on paired trajectories.
            pole=np.array([1.,-.22,0.])
            slope=np.clip((p[:,1]-p[:,2])@pole/3.,.021,.09)
            target=np.clip((y-p[:,0])@pole/slope,-4.,4.)
            mean=x.mean(0)
            scale=np.maximum(x.std(0),[.01,.07,.02,.02,.3,.3,.08,.012,.12,1.])
            a=(x-mean)/scale
            coef=np.linalg.solve(a.T@a+np.eye(a.shape[1])*1.5,a.T@(target-target.mean()))/scale
            lib[f'{m}:{int(n)}']=dict(mean=mean.tolist(),coef=coef.tolist(),offset=float(target.mean()))
    with ARTIFACT.open('x') as f:json.dump(lib,f,indent=2,allow_nan=False)


if __name__=='__main__': identify()
