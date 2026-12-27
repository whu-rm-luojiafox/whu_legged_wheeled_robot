"""Shared features for the stationary takeoff and recovery residual."""
import hashlib,json
from functools import lru_cache
import numpy as np
from drive import ROOT
from manual_prior import SEGMENTS,HISTORY,NIN
from step_skill import network

GAIN=np.array([3.4,2.4,9.,9.,2.,2.,3.,12.,3.,3.],np.float32)
# Joint target offsets [rad] and wheel rate offset [rad/s].
SCALE4=np.array([[.045,.028,2.8]]*5+[[.060,.045,3.0]]*5+
                [[.10,.075,5.]]*5+[[.055,.045,2.6]]*5+[[.025,.02,1.]]*2,np.float32)
REF=ROOT/'runs/incline_reference.npz'
@lru_cache(None)
def targets():
    with np.load(REF) as ref:return ref['history']

def selected_feedback():
    cfg=json.loads((ROOT/'rl/manual.json').read_text(encoding='utf8'))
    alt=cfg.get('stationary')
    if not alt:return None
    path=ROOT/alt['path']
    if (hashlib.sha256(path.read_bytes()).hexdigest()!=alt['sha256'] or
            hashlib.sha256(REF.read_bytes()).hexdigest()!=alt['reference_sha256'] or
            cfg['sha256']!=alt['base_sha256']):
        raise ValueError('Stationary policy or normalization reference mismatch')
    return path

def push_state(p):
    d=p.d
    q=d.qpos[p.qp].reshape(2,3)
    v=d.qvel[p.qv].reshape(2,3)
    gyro=d.sensor('chassis_gyro').data
    return np.r_[-d.xmat[p.base,6],gyro[1],q.mean(0)[[0,2]],v.mean(0),
                 abs(d.xmat[p.base,7]),abs(gyro[0]),abs(gyro[2]),
                 np.abs(q[0,[0,2]]-q[1,[0,2]]),np.abs(v[0]-v[1])]

class Feedback:
    def __init__(self,path):
        self.path=path
        self.push=None
        self.roll_gain=0.
        self.cushion=None
        self.net=network(str(path),NIN)
    def apply(self,p,t,base,u):
        if t%2==0:
            k=t//2
            x=base.obs.copy()
            x[SEGMENTS:-4]=np.clip((base.hist-targets()[k])*GAIN,-4.,4.).ravel()
            q=p.d.qpos[p.qp].reshape(2,3)
            x[-4:]=[12*(q[0,0]-q[1,0]),12*(q[0,2]-q[1,2]),x[-3],x[-2]]
            a=self.net.run(['correction'],{'proprio':x[None]})[0][0]
            if not np.isfinite(a).all():raise ValueError('Nonfinite landing correction')
            c,e,w=a*SCALE4[k]
            self.delta=np.array([c+e,w,c-e]*2)
        u=u+self.delta
        if self.cushion is not None and 18<=t<24:
            e=self.cushion[int(t>=21)]
            u+=np.array([e,0.,-e]*2)
        if t==0:self.launch_roll=p.d.xmat[p.base,7]
        if t==18:self.adjust_roll=abs(p.d.xmat[p.base,7]-1.15*self.launch_roll)>.006
        if self.roll_gain and 18<=t<24 and self.adjust_roll:
            # Reduce the change in roll since the loaded stance before touchdown.
            e=float(np.clip(self.roll_gain*(p.d.xmat[p.base,7]-1.15*self.launch_roll),-.04,.04))
            u+=np.array([e,0.,-e,-e,0.,e])
        if self.push is not None and 7<=t<9:
            if t==7:
                self.trim=np.clip(self.push[:-1]@push_state(p)+self.push[-1],-4.,4.)
            u[1::3]+=self.trim
        return u

if __name__=='__main__':
    from manual_live import ManualLive,selected_manual
    s=ManualLive('1',use_feedback=False)
    if REF.exists():raise FileExistsError(REF)
    for _ in range(65):s.tick()
    s.key('7')
    s.key('7',False)
    hist=[]
    for i in range(2*SEGMENTS):
        s.tick()
        if not i%2:hist.append(s.residual.hist.copy())
    np.savez(REF,history=np.stack(hist),base_hash=hashlib.sha256(selected_manual().read_bytes()).hexdigest())
    print('stored',len(hist),'nominal proprioception windows')
