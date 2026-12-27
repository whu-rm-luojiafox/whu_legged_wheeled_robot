"""Finite-horizon tracking around the double ascent prior. Offline linearization only."""
import json,sys
import numpy as np
import mujoco as mj
from drive import ROOT
from fit_double import plant, approach, expand, Check

def features(p):
    q=p.d.qpos[p.qp].reshape(2,3).mean(0)
    v=p.d.qvel[p.qv].reshape(2,3).mean(0)
    return np.array([-p.d.xmat[p.base,6],p.d.qvel[4],q[0],q[2],v[0],v[2],v[1]])

def state(p):
    return p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy()

def load(p,a,gap=.64):
    q,v,acc,mu,u,gas=a
    p.d.qpos[:]=q
    p.d.qpos[0]-=gap
    p.d.qvel[:]=v
    p.d.qacc_warmstart[:]=acc
    p.m.geom_friction[:,0]=mu
    p.m.actuator_biasprm[6:8,0]=gas
    p.d.ctrl[:6]=u
    mj.mj_forward(p.m,p.d)

def jac(p,u):
    m,d=p.m,p.d
    q,v,a=state(p)
    n=m.nv
    def sim(dx):
        d.qpos[:]=q
        mj.mj_integratePos(m,d.qpos,dx[:n],1.)
        d.qvel[:]=v+dx[n:n*2]
        d.qacc_warmstart[:]=a
        p.advance(u+np.tile(dx[-3:],2))
        return state(p)
    def diff(delta):
        q1,v1,_=sim(delta)
        q2,v2,_=sim(-delta)
        vec=np.empty(n)
        mj.mj_differentiatePos(m,vec,2.,q2,q1)
        return np.r_[vec,(v1-v2)/2]
    h=np.r_[np.full(n,.00004),np.full(n,.003),.003,.15,.003]
    J=np.stack([diff(row)/step for row,step in zip(np.diag(h),h)],axis=1)
    sim(h*0)
    return J[:,:n*2],J[:,n*2:]

def ctrl(path,noise=1.,cost=1.,reg=1.,tick=61):
    p=plant()
    load(p,approach(tick))
    n=p.m.nv
    C=np.zeros((7,n*2))
    C[0,4]=C[1,n+4]=1.
    for i,j in enumerate([0,2,0,2,1]):
        C[i+2,p.qv[[j,j+3]]+(n if i>=2 else 0)]=.5
    # Only the symmetric pitch and limb measurements will be used online.
    q=np.array([.032,.65,.060,.060,1.4,1.4,4.])
    Q=C.T@np.diag(q**-2)@C
    Q[n,n]+=1/.18**2
    Q[n+2,n+2]+=1/.28**2
    Q[2,2]+=1/.045**2
    U=np.diag(np.array([.065,2.2,.065])**-2)*cost
    ref=[]
    linear=[]
    for u in path:
        ref.append(features(p))
        linear.append(jac(p,u))
    P=Q*4
    result=[]
    for A,B in linear[::-1]:
        K=-np.linalg.solve(U+B.T@P@B,B.T@P@A)
        P=Q+K.T@U@K+(A+B@K).T@P@(A+B@K)
        result.append(K)
    # Project full-state feedback onto IMU and encoders with propagated uncertainty.
    sigma=np.r_[[.02,.001,.001,.001,.003,.001],[.006]*14,
                [.085,.01,.025,.02,.05,.02],[.12]*14]
    proc=np.r_[[.001,.0001,.00045,.00005,.00075,.00005],[.0008]*14,
               [.024,.004,.014,.008,.10,.008],[.09]*14]
    D=np.diag(proc**2)*noise
    D[n+p.qv[[1,4]],n+p.qv[[1,4]]]=.8**2
    V=np.diag(np.array([.0015,.017,.001,.001,.045,.045,.23])**2)*reg
    X=np.diag(sigma**2)
    gains=[]
    for (A,B),K in zip(linear,result[::-1]):
        F=np.linalg.solve(C@X@C.T+V,C@X@K.T).T
        gains.append(F)
        M=A+B@F@C
        X=M@X@M.T+D+B@F@V@F.T@B.T
    return np.asarray(ref),np.asarray(gains)

def measure(p,path,ref,gains,a,gap=.64,verbose=False):
    load(p,a,gap)
    p.monitor=Check()
    peak=0
    first=second=False
    for j,u in enumerate(path):
        corr=np.clip(gains[j]@(features(p)-ref[j]),[-.22,-7,-.22],[.22,7,.22])
        p.advance(u+np.tile(corr,2))
        x=p.d.xpos[p.wheels,0].mean()+.068
        z=p.d.xpos[p.wheels,2].mean()-.068
        if 0.1<x<.7 and abs(z-.2)<.001:first=True
        if x>1 and abs(z-.3)<.001:second=True
        peak=max(peak,p.tilt())
        if verbose:print(j,round(x,2),round(z,3),round(p.tilt(),2),round(p.d.qvel[4],2),corr.round(3),p.monitor.body,p.monitor.face)
        if peak>32:break
    return (peak<20 and not p.monitor.body and not p.monitor.face and first and second,round(peak,1),round(p.tilt(),1),round(p.d.qvel[0],2),round(p.d.qvel[4],2),p.monitor.body,p.monitor.face)

def reference(first,second):
    return expand(sum([json.loads((ROOT/f'results/{k}.json').read_text())['x'] for k in (first,second)],[]))

if __name__=='__main__':
    first,second=sys.argv[1:3]
    path=reference(first,second)
    ref,gains=ctrl(path)
    np.savez(ROOT/f'runs/{second}.npz',path=path,ref=ref,gains=gains)
    p=plant()
    for t in range(57,66):
        a=approach(t)
        print(t,measure(p,path,ref,gains,a,verbose=t==61 and '--trace' in sys.argv),measure(p,path,ref,gains*0,a))
