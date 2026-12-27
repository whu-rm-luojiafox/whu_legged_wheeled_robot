"""Adapt takeoff plans for sustained forward acceleration during the tuck."""
from fit_stroke7 import *
from pathlib import Path

DST=ROOT/'runs/accel7.json'


def refine(height):
    # Match a dynamic phase on the accelerating teacher, not a reset posture.
    n=6 if height<=.271 else 10 if height<.316 else 14
    ticks=44
    prev=Preview62()
    start=approach(prev,height,ticks,False,7142)
    p=start.p
    p.footing=None
    q0,v0=p.d.qpos.copy(),p.d.qvel.copy()
    target=approach(prev,.22,ticks+2,False,7142)
    commands=[]
    def state(p):
        v=p.d.qvel[p.qv].reshape(2,3).mean(0)
        q=p.d.qpos[p.qp].reshape(2,3).mean(0)
        return np.r_[p.d.xmat[p.base,6],p.d.qvel[4],p.d.qvel[0],p.d.qvel[2],
                     p.d.qpos[2],q[0],q[2],v]
    for _ in range(n):
        u,_=target.tick()
        commands.append(u.reshape(2,3).mean(0))
    u0=start.last_u.reshape(2,3).mean(0)
    init=np.array(commands)
    alpha=.5+.5*np.cos(np.pi*(np.arange(n)+1)/n)
    init+=alpha[:,None]*(u0-init[0])
    init[:,[0,2]]+=np.gradient(init[:,[0,2]],axis=0)*.65
    target.key('7')
    ref=[]
    path=[]
    for _ in range(12):
        u,_=target.tick()
        ref.append(state(target.p))
        path.append(u.reshape(2,3).mean(0))
    assert target.mode==1
    nominal=np.vstack((init,path))
    # First stabilize compression and the first four extension frames.
    basis=np.zeros((n+12,8))
    x=np.arange(1,n+1)/n
    basis[:n,:4]=np.column_stack((np.sin(np.pi*x),np.sin(np.pi*x*2),x**3,np.sin(np.pi*x*3)))
    for k in range(4):basis[n+2*k:n+2*k+2,k+4]=1
    scale=np.array([.088,3.,.088])
    def plan(a):
        return nominal+(basis@a.reshape(-1,3))*scale
    def cost(a,early=False,report=False):
        p.d.qpos[:],p.d.qvel[:]=q0,v0
        p.d.qacc_warmstart[:]=0
        mj.mj_forward(p.m,p.d)
        y=[]
        for j,cmd in enumerate(plan(a)):
            p.advance(np.tile(cmd,2))
            if j in (n+3,n+7,n+11):
                y.append(state(p)-ref[j-n])
                if early:break
        if report:return y[-1]
        err=y[0]*[50,2,3,3,20,4,4,.06,.04,.06]
        if early:return np.r_[err,a*.08]
        return np.r_[err*.20,y[1]*[24,1,1,2,15,3,3,.02,.02,.02],
                     y[-1]*[110,9,4,6,45,4,4,.04,.03,.04],a*.06]
    a=least_squares(lambda b:cost(np.r_[b,np.zeros(12)],True),np.zeros(12),max_nfev=16,
                    ftol=.001,diff_step=.002)
    opt=least_squares(cost,np.r_[a.x,np.zeros(12)],max_nfev=18,ftol=.001,diff_step=.002)
    return dict(mode=1,speed=start.op.speed,lead=target.jump_speed-start.op.speed,
                height=height,n=n,targets=plan(opt.x)[:n+8].tolist(),
                err=round(opt.cost,5),after=cost(opt.x,report=True).round(5).tolist())


if __name__=='__main__':
    if DST.exists():raise FileExistsError(DST)
    with ProcessPoolExecutor(4) as pool:
        rows=[]
        for row in pool.map(refine,(.225,.23,.24,.25,.26,.27,.2711,.28,.29,.30,.31,.315,.316,.32,.33,.34)):
            print(row['height'],row['err'],row['after'][:5],flush=True)
            rows.append(row)
    with DST.open('x') as f:json.dump(rows,f,indent=2)
