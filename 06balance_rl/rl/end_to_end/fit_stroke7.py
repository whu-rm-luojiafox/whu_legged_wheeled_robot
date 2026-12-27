"""Warm-start the variable takeoff policy using native bounded trajectory optimization.
Only track the moving teacher after propulsion, never impose a height at launch.
"""
from fit_launch7 import *
from stroke7 import length, FILE


def fit_air(job):
    ticks,height,*extra=job
    boost,n=extra if extra else (False,length(height))
    prev=Preview62()
    s=approach(prev,height,ticks,boost,7153)
    g=approach(prev,.22,ticks,boost,7153)
    speed=g.op.speed
    u0=s.last_u.reshape(2,3).mean(0)
    guide=g.last_u.reshape(2,3).mean(0)
    p=s.p
    p.footing=None
    q0,v0=p.d.qpos.copy(),p.d.qvel.copy()
    def state(p):
        v=p.d.qvel[p.qv].reshape(2,3).mean(0)
        q=p.d.qpos[p.qp].reshape(2,3).mean(0)
        return np.r_[p.d.xmat[p.base,6],p.d.qvel[4],p.d.qvel[0],p.d.qvel[2],
                     p.d.qpos[2],q[0],q[2],v]
    g.key('7')
    path=[]
    refs=[]
    for _ in range(12):
        cmd,_=g.tick()
        path.append(cmd.reshape(2,3).mean(0))
        refs.append(state(g.p))
    assert g.motion
    # Start from a partial tuck driven by the entry posture. All targets,
    # including the final tuck and the push, are optimized together.
    frac=(np.arange(n)+1)/max(n,1)
    prefix=u0+(.5-.5*np.cos(np.pi*frac[:,None]))*(guide-u0)*.87
    if n:prefix[:,[0,2]]+=np.gradient(prefix[:,[0,2]],axis=0)*.7
    prior=np.vstack((prefix,path))
    basis=np.zeros((n+12,7))
    if n:basis[:n,:3]=profile(n)
    for k in range(4):basis[n+2*k:n+2*k+2,k+3]=1.
    if not n:basis=basis[:,3:]
    scale=np.array([.10,3.5,.10])
    def plan(x):
        return prior+(basis@x.reshape(-1,3))*scale

    def cost(x,report=False):
        p.d.qpos[:],p.d.qvel[:]=q0,v0
        p.d.qacc_warmstart[:]=0.
        mj.mj_forward(p.m,p.d)
        vals=[]
        for j,cmd in enumerate(plan(x)):
            p.advance(np.tile(cmd,2))
            if j in (n+7,n+11):vals.append(state(p)-refs[j-n])
        if report:return vals[-1]
        return np.r_[vals[0]*[24,1,2,2,20,3,3,.03,.02,.03],
                     vals[1]*[96,7,6,6,45,4,4,.04,.05,.04],x*.09]
    opt=least_squares(cost,np.zeros(3*basis.shape[1]),max_nfev=19,ftol=.001,diff_step=.0004)
    return dict(mode=g.mode, speed=speed,height=height,n=n,targets=plan(opt.x)[:n+8].tolist(),
                err=round(opt.cost,5),after=cost(opt.x,True).round(5).tolist())


if __name__=='__main__':
    if FILE.exists():raise FileExistsError(FILE)
    jobs=[(t,h) for t in (0,55,120) for h in (.17,.185,.20,.21,.22,.23,.25,.27,.272,.29,.31,.325,.34)]
    with ProcessPoolExecutor(4) as pool:
        rows=[]
        for row in pool.map(fit_air,jobs):
            print(row['mode'],row['height'],row['err'],row['after'][:5],flush=True)
            rows.append(row)
    with FILE.open('x') as f:json.dump(rows,f,indent=2)
