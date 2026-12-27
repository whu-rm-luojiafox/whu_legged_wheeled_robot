"""Fit a bounded deep-roll recovery suffix in native MuJoCo. No firmware I/O."""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import argparse
import json
import numpy as np
import mujoco as mj
from drive import ROOT
from manual_live import ManualLive
from recovery_search import interpolate, HIPS
from tipped_recovery import POINTS, PERIODS

RESULTS = ROOT/'results'
ROLL = RESULTS/'v5_cases/roll.json'


@lru_cache(None)
def recorded():
    """Follow V4 to the last instant before the driver commands recovery."""
    log = json.loads(ROLL.read_text(encoding='utf-8'))
    i = next(i for i,r in enumerate(log) if r['t']==25.72)
    row = log[i]
    s = ManualLive(row['course'])
    p,d = s.p,s.p.d
    state = row['plant_state']
    d.qpos[:],d.qvel[:],d.ctrl[:] = state['qpos'],state['qvel'],state['ctrl']
    d.time = log[i+1]['action_time']
    d.qacc_warmstart[:] = state['warmstart']
    p.envelope.update()
    mj.mj_forward(p.m,d)
    d.qacc_warmstart[:] = state['warmstart']
    s.op.speed = row['ref']
    s.op.height = s.op.length = row['height']
    s.op.turn = 0.
    for k in row['held']:
        s.key(k)
    for step in log[i+1:]:
        if '+R' in step['keys'] and s.phase=='OFF':
            break
        for k in step['keys']:
            s.key(k[1:],k[0]=='+')
        s.tick()
    assert s.phase=='OFF' and abs(p.tilt()-131.765)<.02
    return d.time, d.qpos.copy(), d.qvel.copy(), d.qacc_warmstart.copy()


def fixture(case, controller=ManualLive):
    """Synthetic variants change friction and preload after the incident only."""
    mirror,wait,friction,gas = case
    s = controller('0',friction=friction)
    s.power()
    p,d = s.p,s.p.d
    d.time,d.qpos[:],d.qvel[:],d.qacc_warmstart[:] = recorded()
    if mirror:
        # Reflection of the start state only. Both legs have identical joint axes.
        d.qpos[[1,4,6]] *= -1.
        d.qvel[[1,3,5]] *= -1.
        for a,offset in [(d.qpos,7),(d.qvel,6)]:
            a[offset:] = a[offset:].reshape(2,7)[::-1].ravel().copy()
        # Payload hull is asymmetric. Keep the reflected *initial* state
        # 0.07 mm clear of the fixture, instead of starting 13.63 mm inside.
        d.qpos[2] += .0137
        d.qacc_warmstart[:] = 0.
    p.m.actuator_biasprm[6:,0] = gas
    p.m.actuator_gainprm[:6] = p.m.actuator_biasprm[:6] = 0.
    p.envelope.update()
    mj.mj_forward(p.m,d)
    s.off_ticks = 73
    for _ in range(wait):
        s.tick()
    return s


class Impact:
    """800 Hz summed normal load, excluding both tires and internal contacts."""
    def __init__(self,p):
        self.ground = {p.floor_id,p.step_id}
        self.tires = set(p.wheel_geoms)
        self.f = np.empty(6)
        self.peak = self.probe = self.peak_point = 0.
        self.part = ''
        self.samples = []

    def observe(self,p):
        load = 0.
        for i,c in enumerate(p.d.contact):
            a,b = c.geom
            if b in self.ground:
                a,b = b,a
            if a not in self.ground or b in self.tires or c.dist>0:
                continue
            mj.mj_contactForce(p.m,p.d,i,self.f)
            load += self.f[0]
            if self.f[0]>self.peak_point:
                self.part = p.m.body(p.m.geom_bodyid[b]).name
                self.peak_point = self.f[0]
            if p.m.geom(b).name=='front_probe':
                self.probe = max(self.probe,self.f[0])
        self.samples.append(load)
        self.peak = max(self.peak,load)

    def impulse(self,p):
        return np.convolve(self.samples,np.ones(8),'valid').max()*p.m.opt.timestep


@lru_cache(None)
def prefix(case):
    s = fixture(case)
    p,d = s.p,s.p.d
    p.footing = None
    q0 = d.qpos.copy()
    path = interpolate(p,POINTS[:4],PERIODS[:4])
    for u in path:
        p.advance(u)
    return s,q0,len(path),d.time,d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy()


def trial(params,case):
    s,q0,split,t0,q,v,acc = prefix(case)
    p,d = s.p,s.p.d
    d.qpos[:] = q0
    path = interpolate(p,list(POINTS[:4])+params.tolist(),PERIODS)[split:]
    d.time,d.qpos[:],d.qvel[:],d.qacc_warmstart[:] = t0,q,v,acc
    p.envelope.update()
    mj.mj_forward(p.m,d)
    p.monitor = hit = Impact(p)
    speed = tilt_tail = rate = gyro = 0.
    vel = d.qvel[:3].copy()
    cost = 0.
    for i in range(-len(path),24):
        if i==0:
            handoff = p.tilt()
            s.handoff('DRIVE',.20)
        u = path[i] if i<0 else s.drive_tick()[0]
        p.advance(u)
        tilt = p.tilt()
        r = np.linalg.norm(d.qvel[3:6])
        speed = max(speed,np.linalg.norm(d.qvel[:3]-vel))
        vel[:] = d.qvel[:3]
        gyro = max(gyro,r)
        rate = max(rate,np.max(np.abs(d.qvel[p.qv[HIPS]])))
        cost += .013*r + .006*np.mean(np.abs(d.qvel[p.qv[HIPS]]))
        if i>=-6:
            cost += .017*tilt + .16*np.linalg.norm(d.qvel[:2]) + .08*r
            tilt_tail = max(tilt_tail,tilt)
    impulse = hit.impulse(p)
    cost += 2.*impulse + .008*hit.peak + .002*hit.probe
    cost += 2.8*speed + .57*gyro + .14*rate + .15*tilt_tail + .15*handoff
    cost += 2.4*max(0.,tilt_tail-15.) + 2.*tilt
    return float(cost),[round(float(x),2) for x in (hit.peak,impulse,gyro,rate,tilt_tail,handoff,tilt)]


def score(job):
    x,cases = job
    res = [trial(x,c) for c in cases]
    cost = [r[0] for r in res]
    return .6*np.mean(cost)+.4*max(cost),[r[1] for r in res]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--iters',type=int,default=24)
    ap.add_argument('--pop',type=int,default=24)
    ap.add_argument('--workers',type=int,default=3,choices=(1,2,3))
    ap.add_argument('--seed',type=int,default=527)
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    center = np.array(POINTS[4:],float)
    sigma = np.array([[.11,.055,1.5],[.18,.12,2.],[.16,.14,2.],[.14,.12,1.7],[.09,.07,1.1]])
    lower = .08*sigma
    cases = [(False,0,1.,100.), (True,10,1.,100.),(False,40,.93,96.),(True,22,1.04,103.),(False,76,1.07,102.)]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for it in range(args.iters):
            pop = rng.normal(center,sigma,(args.pop,*center.shape))
            pop = np.clip(pop,[[-.12,-.90,-8.]],[[2.9,.235,8.]])
            pop[0] = center
            if it:
                pop[1:4] = elite[:3]
            sub = cases[:1+int(it>=4)+int(it>=10)+int(it>=15)+int(it>=20)]
            res = list(pool.map(score,[(x,sub) for x in pop]))
            ids = np.argsort([s for s,r in res])
            elite = pop[ids[:max(4,args.pop//5)]]
            center = .20*center+.8*elite.mean(0)
            sigma = np.maximum(lower,.32*sigma+.68*elite.std(0))
            cost,stats = res[ids[0]]
            print(it,round(cost,2),stats,flush=True)
            output = dict(seed=args.seed,iteration=it,points=elite[0].tolist(),metrics=stats)
            (RESULTS/'righting5_fit.json').write_text(json.dumps(output,indent=2)+'\n')


if __name__=='__main__':
    main()
