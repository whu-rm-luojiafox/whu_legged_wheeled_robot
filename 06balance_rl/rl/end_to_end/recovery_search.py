"""Search low-impact, rate-bounded righting paths and verify their PPO handoff."""
import argparse
import concurrent.futures
from functools import lru_cache
import json
import numpy as np
import mujoco as mj
from skills import OUT, OUTPUT, POSE, classify, net, start, world

ROOT = OUT/'adaptive'
MODEL = (OUTPUT/'preview.txt').read_text().strip()
HIPS = [0,2,3,5]


def interpolate(p, points, periods, mirror=False):
    # Each via point gives mean hip angle, half separation, wheel velocity
    # and (optionally) the two left/right differences. Units are rad and rad/s.
    q = p.d.qpos[p.qp].copy()
    q[1::3] = 0.
    goals = [q]
    for c,h,w,*asym in points:
        dc,dh = asym or (0.,0.)
        a = np.array([c+dc+h+dh,w,c+dc-h-dh,c-dc+h-dh,w,c-dc-h+dh])
        goals.append(a[[3,4,5,0,1,2]] if mirror else a)
    goals = np.array(goals)
    # Bound motion starting with the measured angles, including large offsets
    # after a fall. Never wrap a physical encoder across 2*pi.
    n = np.maximum(periods,np.ceil(abs(np.diff(goals[:,HIPS],axis=0)).max(1)/.16).astype(int))
    t = np.cumsum([0,*n])
    return np.array([np.interp(np.arange(1,t[-1]+1),t,y) for y in goals.T]).T


@lru_cache(None)
def load_spec(kind):
    return json.loads((ROOT/(kind+'.json')).read_text())


def recovery(p,kind):
    key = {'left':'left_soft','front':'front_soft'}.get(kind,kind)
    spec = load_spec(key)
    points,periods=spec['points'],spec['periods']
    if kind=='right':
        # Finish the roll under rate control before returning to balance.
        points=points+[[.35,-.55,0.]]
        periods=periods+[23]
    return interpolate(p,points,periods,kind=='right')


@lru_cache(None)
def init(pose,seed,wait):
    p=world()
    p.reset(*POSE[pose],seed=seed,drop=True)
    for _ in range(wait):
        p.advance(np.zeros(6),False)
    return p.d.qpos.copy(),p.d.qvel.copy(),classify(p.d.xmat[p.base])


def cost_rollout(points,periods,case,verbose=False,full=False):
    q,v,kind=init(*case)
    p=world()
    d=p.d
    mj.mj_resetDataKeyframe(p.m,d,0)
    d.qpos[:],d.qvel[:]=q,v
    mj.mj_forward(p.m,d)
    path=interpolate(p,points,periods,kind=='right')
    hip=p.qv[HIPS]
    init_tilt=p.tilt()
    peak=rate=gyro=impact=travel=accel=bounce=spin=0.
    tail=0
    force=np.zeros(6)
    last=d.qvel[:3].copy()
    contact_trace=[]
    swings=0.
    for i in range(len(path)+53):
        if i<len(path):
            ctrl=path[i]
        else:
            if i==len(path):
                op=start(p,net(MODEL),False)
                op.height=.20
                op.length=.22
            ctrl,_=op.tick()
        if full and i<len(path)+8:
            d.ctrl[:6]=ctrl
            p.m.actuator_gainprm[:6]=p.gains
            p.m.actuator_biasprm[:6]=p.bias
            for _ in range(16):
                mj.mj_step(p.m,d)
                normal=0.
                for j,c in enumerate(d.contact):
                    if p.floor_id in c.geom and not any(g in p.wheel_geoms for g in c.geom):
                        mj.mj_contactForce(p.m,d,j,force)
                        normal+=force[0]
                contact_trace.append(normal)
            mj.mj_forward(p.m,d)
        else:
            p.advance(ctrl)
        angle=p.tilt()
        peak=max(peak,angle)
        rate=max(rate,max(abs(d.qvel[hip])))
        travel+=np.mean(abs(d.qvel[hip]))*.02
        speed=np.linalg.norm(d.qvel[3:6])
        gyro=max(gyro,speed)
        spin+=speed*.02
        accel=max(accel,np.linalg.norm(d.qvel[:3]-last))
        last[:]=d.qvel[:3]
        # Penalize sampled non-wheel contact shocks, plus changes in base
        # velocity so impulses between successive control samples also count.
        if p.other_contact():
            bounce+=1
            for j,c in enumerate(d.contact):
                if p.floor_id in c.geom and not any(g in p.wheel_geoms for g in c.geom):
                    mj.mj_contactForce(p.m,d,j,force)
                    impact=max(impact,force[0])
        if i>=len(path)-10:
            swings+=angle
        if i>=len(path)+38:
            tail+=int(angle<7 and not p.other_contact() and np.linalg.norm(d.qvel[:2])<.42)
        if verbose and i%10==0:print(i,round(angle,2),round(rate,2),round(impact))
    success=tail>=12
    score=12*success+.28*tail-.035*angle-.0025*swings-.022*max(peak-init_tilt,0.)
    score-=.21*travel+.16*rate+.16*gyro+.65*spin+.012*bounce
    score-=2.25*accel+.0011*impact+.018*len(path)
    if full:
        impact=max(contact_trace)
        impulse=max(np.convolve(contact_trace,np.ones(8),'valid'))*p.m.opt.timestep
        score-=.7*impulse+.0015*impact+.27*gyro+.2*travel
    return float(score),[round(float(x),2) for x in (success,rate,travel,gyro,impact,accel,peak,angle)]


def evaluate(job):
    x,n,cases,full=job
    scores,rows=zip(*(cost_rollout(x,n,k,full=full) for k in cases))
    return .65*np.mean(scores)+.35*min(scores),rows


def train(pool,kind,args):
    rng=np.random.default_rng(args.seed)
    d=1 if kind=='front' else -1
    side=kind in ('side','right','left')
    mu=np.array([[.15-1.5*d,-.87,0],[.15-2.8*d,-.84,0],[.15-2.8*d,.1,0],
                 [.15-2.2*d,.13,d*3],[.15-1.1*d,-.14,d*3],[.18,-.52,0]])
    n=[13]*6
    sigma=np.tile([.15,.12,3.],(6,1))
    if side:
        mu=np.array([[.1,-.35,0,1.,.15],[.1,-.48,0,1.35,0],[.2,-.2,0,1.,0],
                     [.25,-.26,0,-.3,.3],[.1,-.5,0,-.65,0],[.2,-.5,0,0,0]])
        n=[14,9,9,9,12,13]
        sigma=np.tile([.6,.28,4.,.6,.25],(6,1))
    if kind=='inverted':
        mu=np.array([[2.65,-.35,0],[3.0,.18,1.],[2.7,.15,2.],[2.25,.05,-4.],[1.4,-.24,4.],[.22,-.5,0]])
        sigma*=1.85
    if args.initial:
        saved=load_spec(args.initial)
        mu=np.array(saved['points'])
        n=saved['periods']
        sigma*=.4
    lower=sigma*.12
    best=mu
    for it in range(args.iters):
        xs=rng.normal(mu,sigma,(args.pop,*mu.shape))
        xs[:,:,0]=np.clip(xs[:,:,0],-3.,3.1)
        xs[:,:,1]=np.clip(xs[:,:,1],-.94,.23)
        xs[:,:,2]=np.clip(xs[:,:,2],-15.,15.)
        if side:xs[:,:,3:]=np.clip(xs[:,:,3:],[-1.75,-.44],[1.75,.44])
        xs[0]=best
        xs[1]=mu
        cases=[(kind,111,70),(kind,286,5),(kind,24,130)]
        if side:cases=[('left',31,50),('right',31,60),('left',147,70),('right',117,110)]
        if kind=='right':cases=[('right',87,60),('inverted',31,105),('right',101,75),('right',110,3)]
        if kind=='left':cases=[('left',11,20),('left',41,77),('left',77,42)]
        if kind=='inverted':cases=[('inverted',135,69),('inverted',579,35)]
        cases=cases[:1+it//6]
        res=list(pool.map(evaluate,[(x,n,cases,args.full) for x in xs]))
        idx=np.argsort([s for s,r in res])[::-1]
        elite=xs[idx[:max(4,args.pop//5)]]
        best=elite[0]
        mu=.28*mu+.72*elite.mean(0)
        sigma=np.maximum(lower,.32*sigma+.68*elite.std(0))
        print(kind,it,round(res[idx[0]][0],2),res[idx[0]][1],flush=True)
        (ROOT/((args.output or kind)+'.json')).write_text(json.dumps(dict(points=best.tolist(),periods=n),indent=2))


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('kinds',nargs='+')
    cli.add_argument('--iters',type=int,default=15)
    cli.add_argument('--pop',type=int,default=22)
    cli.add_argument('--workers',type=int,default=7)
    cli.add_argument('--seed',type=int,default=92)
    cli.add_argument('--initial')
    cli.add_argument('--output')
    cli.add_argument('--full', action='store_true')
    args=cli.parse_args()
    with concurrent.futures.ProcessPoolExecutor(args.workers) as pool:
        for kind in args.kinds:train(pool,kind,args)
