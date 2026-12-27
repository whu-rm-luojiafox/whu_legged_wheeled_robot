"""Rear roll recovery with bounded hip references from the measured initial pose.

The first four waypoints come from the earlier righting primitive. Optimize only
the final three waypoints, including a 10 ms chassis contact impulse cost.
Run with --verify to compare the selected controller and original primitive.
"""
import json
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco as mj
from drive import ROOT
from recovery_search import interpolate, load_spec, recovery, HIPS

FILE = ROOT / 'rl/rear.json'
BASE = load_spec('rear')
PERIODS = [10, 8, 9]


def make_path(p, suffix):
    return interpolate(p, BASE['points'][:4]+suffix, BASE['periods'][:4]+PERIODS)


def rear_path(p):
    params = json.loads(FILE.read_text())
    if params['periods'] != PERIODS:
        raise ValueError('Unexpected rear recovery timing')
    return make_path(p, params['points'])


@lru_cache(maxsize=12)
def prepare(course, seed=31, wait=0, mu=1.):
    from live_control import Live
    s = Live(course,seed=seed,friction=mu)
    p = s.p
    p.footing = None
    for _ in range(wait):
        s.tick()
    p0 = p.d.qpos.copy()
    prefix=interpolate(p,BASE['points'][:4],BASE['periods'][:4])
    for u in prefix:
        p.advance(u)
    return s,p0,len(prefix),p.d.qpos.copy(),p.d.qvel.copy(),p.d.qacc_warmstart.copy(),prefix[-1]


class Impact:
    """Peak summed normal force on non-wheel chassis contacts at 800 Hz."""
    def __init__(self):
        self.force = np.zeros(6)
        self.peak = 0.
        self.elapsed = 0.
        self.samples = []

    def observe(self, p):
        total = 0.
        for i, c in enumerate(p.d.contact):
            if p.floor_id not in c.geom or any(g in p.wheel_geoms for g in c.geom):
                continue
            mj.mj_contactForce(p.m,p.d,i,self.force)
            total += self.force[0]
        self.peak = max(total,self.peak)
        self.elapsed += (total > 0)*p.m.opt.timestep
        self.samples.append(total)

    def impulse(self,p):
        return np.convolve(self.samples,np.ones(8),'valid').max()*p.m.opt.timestep


def trial(x, case, length=23, trace=False):
    s, q0, split, q, v, acc, u0 = prepare(*case)
    p=s.p
    d=p.d
    p.monitor=Impact()
    d.qpos[:]=q0
    path=make_path(p,x.tolist())[split:]
    d.qpos[:],d.qvel[:],d.qacc_warmstart[:],d.ctrl[:6]=q,v,acc,u0
    p.envelope.update()
    mj.mj_forward(p.m,d)
    peak=tail=gyro=accel=0.
    hip=p.qv[HIPS]
    cost=0.
    speed=d.qvel[:3].copy()
    for k in range(len(path)+length):
        i=k-len(path)
        if i==0:
            s.op.length=.22
            s.handoff('DRIVE',.20)
        u=path[k] if i<0 else s.drive_tick()[0]
        p.advance(u)
        tilt=p.tilt()
        rate=np.linalg.norm(d.qvel[3:6])
        vel=np.linalg.norm(d.qvel[:2])
        dv=np.linalg.norm(d.qvel[:3]-speed)
        speed[:]=d.qvel[:3]
        gyro=max(gyro,rate)
        peak=max(peak,abs(d.qvel[hip]).max())
        accel=max(accel,dv)
        cost+=.15*rate+.035*abs(d.qvel[hip]).mean()+.4*vel+.3*p.other_contact()
        if i>=-6:
            cost+=.09*tilt+.18*rate+.7*vel
        if i==-1:
            cost+=.72*tilt+1.3*rate+1.2*vel+5*np.mean(abs(u[HIPS]-[-.2,.82]*2))
        if i>=0:
            tail=max(tail,tilt)
            if i>=5 and tilt>26:
                cost+=190+length-i
                break
        if trace:
            print(i,*(round(float(a),3) for a in [tilt,vel,rate,d.qpos[2],*u[:3]]),p.other_contact())
    score=cost+.6*tail+2.2*gyro+14*accel+.6*peak+1.2*tilt+12*vel
    impact=p.monitor
    score+=.025*impact.peak+8.*impact.impulse(p)+20*impact.elapsed
    return score, [round(float(a),3) for a in (tilt,vel,gyro,accel,peak,tail,impact.peak,impact.impulse(p))]


def score(job):
    x,cases,horizon=job
    data=[trial(x,case,horizon) for case in cases]
    return np.mean([r[0] for r in data])+.5*max(r[0] for r in data),data[0][1]


def optimize(args):
    rng=np.random.default_rng(args.seed)
    center=np.array([[1.56,-.105,-2.],[.89,-.25,3.],[.2,-.48,6.]])
    if args.resume:
        center=np.array(json.loads(FILE.read_text())['points'])
    sigma=np.tile([.21,.18,5.],(3,1))*args.scale
    floor=sigma*.05
    cases=[('3',),('5',),('3',31,120,.95),('3',76,35,1.05)]
    with ProcessPoolExecutor(max_workers=5) as pool:
        for it in range(args.iters):
            xs=np.clip(rng.normal(center,sigma,(args.pop,*center.shape)),
                       [[.75,-.78,-15.],[.48,-.6,-12.],[-.12,-.69,-12.]],
                       [[2.39,.24,15.],[1.31,.07,15.],[.48,-.2,15.]])
            xs[0]=center
            if it:
                xs[1:4]=elite[:3]
            group=cases[:1+int(it>=args.iters*.58)+int(it>=args.iters*.81)+int(it>=args.iters*.93)]
            horizon=20 if it<args.iters*.72 else 36
            fits=list(pool.map(score,[(x,group,horizon) for x in xs]))
            rank=np.argsort([r[0] for r in fits])
            elite=xs[rank[:max(5,args.pop//5)]]
            center=.17*center+.83*elite.mean(0)
            sigma=np.maximum(floor,.31*sigma+.69*elite.std(0))
            cost,metrics=fits[rank[0]]
            print(it,round(cost,2),metrics,flush=True)
            (ROOT/'results/rear_candidate.json').write_text(json.dumps(dict(points=elite[0].tolist(),periods=PERIODS),indent=2))


def verify_case(job):
    """Replay both controllers in Live with identical drop and enable timing."""
    from live_control import Live
    course,seed,wait,mu,baseline=job
    s=Live(course,seed=seed,friction=mu)
    for _ in range(wait):
        s.tick()
    s.key('R')
    result=dict(course=course,seed=seed,wait=wait,friction=mu,kind=s.kind,baseline=baseline)
    if s.kind!='rear':
        return result
    p=s.p
    p.monitor=Impact()
    if baseline:
        s.path=recovery(p,'rear')
        s.recheck=len(s.path)+64
    else:
        np.testing.assert_allclose(s.path, rear_path(p), atol=1.e-7)
    n=len(s.path)
    peak=0.
    for i in range(n+100):
        s.tick()
        if i==n-1:
            result['handoff_deg']=round(p.tilt(),3)
        if i==n+63:
            result['check_deg']=round(p.tilt(),3)
        if i<n+64:
            peak=max(peak,np.linalg.norm(p.d.qvel[3:6]))
        if s.phase=='OFF':
            break
    result.update(path_ticks=n,phase=s.phase,final_deg=round(p.tilt(),3),
                  gyro_rad_s=round(float(peak),3),
                  peak_n=round(float(p.monitor.peak),2),
                  peak_10ms_ns=round(float(p.monitor.impulse(p)),3),
                  passed=s.phase=='DRIVE' and p.tilt()<7. and not p.other_contact())
    return result


def verify():
    cases=[(31,0,1.),(31,50,1.),(31,160,1.),(31,0,.95),(31,0,1.05),
           (11,0,1.),(17,30,.97),(24,60,1.04),(71,120,1.02),(117,0,1.)]
    jobs=[(key,*case,False) for key in ('3','5') for case in cases]
    jobs.extend([(key,*cases[0],True) for key in ('3','5')])
    with ProcessPoolExecutor(max_workers=5) as pool:
        rows=list(pool.map(verify_case,jobs))
    rear=[r for r in rows if r['kind']=='rear' and not r['baseline']]
    result=dict(tested=len(rear),passed=sum(bool(r['passed']) for r in rear),
                note='Rear classification only. Impact starts at enable, excludes passive drop.',
                cases=rows)
    print(result['passed'], '/', result['tested'], 'rear classifications passed')
    for row in rows:
        if row.get('passed') is False or row.get('wait')==0 and row['seed']==31:
            print(row)
    (ROOT/'results/rear_verify.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--resume',action='store_true')
    parser.add_argument('--seed',type=int,default=512)
    parser.add_argument('--pop',type=int,default=30)
    parser.add_argument('--iters',type=int,default=18)
    parser.add_argument('--scale',type=float,default=1.6)
    parser.add_argument('--verify',action='store_true')
    args=parser.parse_args()
    if args.verify:
        verify()
    else:
        optimize(args)
