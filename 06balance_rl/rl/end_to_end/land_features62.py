"""Shared contract. The first 76 entries are the frozen manual policy's input."""
import numpy as np
GAIN=np.array([.078,.088,4.,.044,.046,2.8],np.float32)
DIFF=np.array([3.,3.,.1,.068,.1],np.float32)
START=18
SPAN=13
WIDTH=81

def features(s):
    p=s.p
    a,b=p.d.qpos[p.qp].reshape(2,3)
    v,w=p.d.qvel[p.qv].reshape(2,3)
    extra=np.r_[(a-b)[[0,2]],v-w].astype(np.float32)*DIFF
    return np.concatenate((s.residual.obs,extra))

def taper(k):
    return min(1.,(SPAN-k)/4.)

def mix(x):
    c,e,r,d,b,z=x
    return (c+e+d+b,r+z,c-e+d-b,c+e-d-b,r-z,c-e-d+b)
