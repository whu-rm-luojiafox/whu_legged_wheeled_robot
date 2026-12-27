"""H5 sensor frames only. Net predicts symmetric and differential corrections."""
import numpy as np
STEPS=11
WIDTH=5*12+STEPS+2
IDX=[0,1,2,3,5,6,7,8,9,11,14,18]
SCALE=np.array([.6,.5,.35,6.,8.,2.,2.,2.,2.,.04,.04,.5],dtype=np.float32)
LIMIT=np.array([.18,.13,6.,.12,.12,4.],dtype=np.float32)

def features(frames,k):
    f=frames[:,IDX]*SCALE
    phase=np.zeros(STEPS,dtype=np.float32)
    phase[k]=2.
    return np.r_[phase,np.clip(f.ravel(),-4,4),frames[-1,16]*.5,frames[-1,17]*.5].astype(np.float32)

def correction(y,k):
    c,e,w,r,b,t=y*LIMIT
    return np.array([c+e+r+b,w+t,c-e+r-b,c+e-r-b,w-t,c-e-r+b])*min(1.,(STEPS-k)/3)
