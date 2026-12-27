"""CPU cross-entropy fit of a rolling rebound residual. Simulation only.

Sample native V6.2 approaches and score short-horizon pitch, lift and
forward wheel travel. Conditioning uses the operator's ramped speed
reference only. Ground truth appears exclusively in this offline search.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
import mujoco as mj

from check_chain7 import Candidate
from chain5 import Rebound, rebound_command, parameters
from drive import ROOT, R
from drive6_runtime import trial_drive
from explore62 import Preview62


def capture(job):
    n, seed = job
    rng = np.random.default_rng(seed)
    mu, gas, wait = rng.uniform(.90,1.10), rng.uniform(97.,103.), int(rng.integers(42,90))
    s = Candidate('T',seed=seed,friction=mu)
    s.driver = trial_drive(s, Preview62().model)
    p = s.p
    p.m.actuator_biasprm[6:8,0] = gas
    for _ in range(wait):
        s.tick()
    s.key('W')
    for _ in range(n):
        s.tick()
    s.key('7')
    for _ in range(20):
        s.tick()
    assert s.can_chain()
    mask = mj.mjtState.mjSTATE_INTEGRATION
    state = np.empty(mj.mj_stateSize(p.m, mask))
    mj.mj_getState(p.m, p.d, state, mask)
    return state, p.m.geom_friction.copy(), gas, s.jump_speed


def init(data):
    global plant, bank
    plant = Candidate('T').p
    plant.footing = plant.monitor = None
    bank = [(a, b, c, Rebound(v)) for a,b,c,v in data]


def trial(x, i, verbose=False, broad=False):
    p = plant
    state, mu, gas, skill = bank[i]
    p.m.geom_friction[:] = mu
    p.m.actuator_biasprm[6:8,0] = gas
    mj.mj_setState(p.m, p.d, state, mj.mjtState.mjSTATE_INTEGRATION)
    if broad:
        # Move the OFFLINE reset state toward the start of the same flat shelf
        # to score the pitching response before testing on the shorter shelf.
        p.d.qpos[0] -= .11
    p.envelope.update()
    mj.mj_forward(p.m, p.d)
    d = p.d
    cost = 0.
    first_wheel = max(d.xpos[p.wheels,0])
    for k in range(20, 42):
        u = rebound_command(p,k,skill,parameters()+x)
        p.advance(u)
        pitch, rate = d.xmat[p.base,6], d.qvel[4]
        vx, vz = d.qvel[0], d.qvel[2]
        reach = max(d.xpos[p.wheels,0])-first_wheel
        wheel = min(d.xpos[p.wheels,2])-R-.2
        if verbose:
            print(k, *np.round([pitch, rate, vx, vz, reach, wheel],3))
        if abs(pitch) > .22 or p.other_contact():
            return cost + 120 + (42-k)*8.
        cost += 40.*max(0.,abs(pitch)-.075) + .24*abs(rate)
        if k in (25, 27, 29, 31, 33, 35, 38, 41):
            target = np.array([
                (.005,-1.22,1.79,1.30,.24), (.050,-1.10,1.86,1.67,.315),
                (.042,1.33,1.62,1.78,.368), (-.012,1.53,1.51,.925,.344),
                (-.032,-.05,1.71,.49,.205), (-.022,-.17,1.76,.36,.15),
                (.012,-.59,1.78,-.14,.144), (.016,.08,1.79,-.63,.182)
            ][(k-25)//2 if k<38 else 6 if k==38 else 7])
            actual = np.array([pitch, rate, vx, vz, d.ten_length[0]])
            cost += np.linalg.norm((actual-target)*[47.,1.8,8.,5.,40.])
        if k in (30,31,32,33):
            cost += 640.*max(0., reach-[.344,.388,.438,.510][k-30])
            cost += 100.*max(0., [.0,.05,.133,.205][k-30]-wheel)
        if k >= 33:
            cost += 40.*abs(pitch)+1.2*abs(rate)
    return float(cost)


def score(job):
    x, idx, broad = job
    losses = [trial(x, i, broad=broad) for i in idx]
    return float(np.mean(losses) + .4*max(losses) +
                 .35*np.linalg.norm(x/[.08,.08,5.]))


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag', default='calibration')
    cli.add_argument('--epochs', type=int, default=24)
    args=cli.parse_args()
    if not args.tag.replace('_','').isalnum():
        cli.error('Invalid tag')
    out=ROOT/'results'/f'fit_chain7_{args.tag}.json'
    if out.exists():
        cli.error('Choose a new calibration name')
    rng=np.random.default_rng(37731)
    cases=[(64,81255),(64,81251),(63,81252),(64,81253)]
    with ProcessPoolExecutor(3) as pool:
        states=list(pool.map(capture,cases))
    center=np.zeros((5,3))
    sigma=np.tile([.024,.015,1.75],(5,1))
    floor=sigma*.05
    best=center[None]
    log=[]
    with ProcessPoolExecutor(3,initializer=init,initargs=(states,)) as pool:
        for e in range(args.epochs):
            points=np.clip(center+rng.normal(size=(24,5,3))*sigma,
                           [-.18,-.15,-8.],[.18,.15,8.])
            points[:len(best[:3])]=best[:3]
            points[3]=center
            idx=[0,1] if e<13 else [0,1,2] if e<19 else [0,1,2,3]
            losses=np.array(list(pool.map(score,[(x,idx,e<17) for x in points])))
            best=points[losses.argsort()[:6]]
            sigma=np.maximum(floor, .35*sigma+.65*best.std(0))
            center=.12*center+.88*best.mean(0)
            log.append(dict(epoch=e, loss=float(min(losses)), mean=float(losses.mean()),
                            offsets=best[0].tolist()))
            print(e, round(losses.min(),3), round(float(np.median(losses)),3),flush=True)
    with out.open('x') as f:
        json.dump(dict(cases=cases, offsets=best[0].tolist(), log=log), f, indent=2)
    init(states)
    print([trial(best[0], k, k==1) for k in range(len(states))])


if __name__ == '__main__':
    main()
