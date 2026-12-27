"""Independent feedback skill. No access to range, contacts or world velocity here."""
import json
from functools import lru_cache
import numpy as np
from drive import ROOT,R

SEGMENTS=14
WIDTH=8
HISTORY=3
NIN=SEGMENTS+WIDTH*HISTORY+2
SCALE=np.array([.135,.18,6.],dtype=np.float32)
NORM=np.array([7.,.4,1.,1.,.09,.09,.7,3.],np.float32)

def frame(p,speed):
    q=p.d.qpos[p.qp].reshape(2,3).mean(0)
    v=p.d.qvel[p.qv].reshape(2,3).mean(0)
    m=p.d.xmat[p.base]
    return np.array([-m[6],p.d.sensor('chassis_gyro').data[1],q[0],q[2],
                     v[0],v[2],v[1]*R-speed,m[7]],np.float32)*NORM

@lru_cache(None)
def network(path,nin=NIN):
    import onnxruntime as ort
    options=ort.SessionOptions()
    options.intra_op_num_threads=1
    net=ort.InferenceSession(str(path),options,providers=['CPUExecutionProvider'])
    if net.get_inputs()[0].shape!=[1,nin] or net.get_outputs()[0].shape!=[1,3]:
        raise ValueError('Incompatible step policy')
    return net

def selected_step():
    import hashlib
    spec=json.loads((ROOT/'rl/step.json').read_text())
    path=ROOT/spec['path']
    if hashlib.sha256(path.read_bytes()).hexdigest()!=spec['sha256']:
        raise ValueError('Unexpected step policy')
    return path

class StepPolicy:
    segments=SEGMENTS
    size=NIN
    scale=SCALE

    def __init__(self,path,speed,height):
        self.net=network(str(path),self.size)
        self.speed=speed
        self.height=height
        self.history=np.zeros((HISTORY,WIDTH),np.float32)
        self.obs=np.zeros(self.size,np.float32)
        self.obs[-2:]=[(speed-2.1)*5,(height-.22)*8]

    def command(self,p,index,prior):
        self.history[:-1]=self.history[1:]
        self.history[-1]=frame(p,self.speed)
        if index==0:self.history[:]=self.history[-1]
        if index%2==0:
            self.obs[:self.segments]=0.
            self.obs[index//2]=2.
            self.obs[self.segments:-2]=self.history.ravel()
            a=self.net.run(None,{'proprio':self.obs[None,:]})[0][0]
            if not np.isfinite(a).all():raise ValueError('Invalid step output')
            c,e,w=a*self.scale
            self.delta=np.array([c+e,w,c-e]*2)
        return prior+self.delta
