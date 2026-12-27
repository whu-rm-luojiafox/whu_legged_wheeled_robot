"""Local least squares around the second launch. Offline fitting only."""
import argparse
import json
import numpy as np
from scipy.optimize import least_squares
import mujoco as mj

import fit_chain7 as fit
from drive import ROOT, R
from chain5 import rebound_command, parameters


def residual(x, i):
    p = fit.plant
    state, mu, gas, skill = fit.bank[i]
    p.m.geom_friction[:] = mu
    p.m.actuator_biasprm[6:8,0] = gas
    d = p.d
    mj.mj_setState(p.m, d, state, mj.mjtState.mjSTATE_INTEGRATION)
    # Enlarge the training shelf behind the second hop to avoid differentiating
    # a hard collision. Validation is always on the unmodified native map.
    d.qpos[0] -= .12
    p.envelope.update()
    mj.mj_forward(p.m, d)
    values = []
    first = max(d.xpos[p.wheels,0])
    for k in range(20,40):
        u = rebound_command(p,k,skill,parameters()+x)
        p.advance(u)
        pitch, rate = d.xmat[p.base,6], d.qvel[4]
        vx, vz = d.qvel[0], d.qvel[2]
        reach = max(d.xpos[p.wheels,0])-first
        wheel = min(d.xpos[p.wheels,2])-R-.2
        if k in (30,31,32,33):
            values.append(200.*max(0.,reach-[.342,.39,.436,.51][k-30]))
            values.append(70.*max(0.,[.008,.05,.135,.2][k-30]-wheel))
        if k in (25,27,29,31,33,35,37,39):
            ref = np.array([
                (.005,-1.22,1.72,1.30,.24),(.060,-1.1,1.77,1.67,.315),
                (.045,1.2,1.61,1.78,.368),(.008,1.5,1.51,.925,.344),
                (-.022,-.05,1.70,.49,.205),(-.018,-.17,1.74,.36,.15),
                (.014,-.59,1.75,.01,.144),(.016,.08,1.76,-.34,.16)
            ][(k-25)//2])
            actual = np.array([pitch, rate, vx, vz, d.ten_length[0]])
            values.extend((actual-ref)*[36.,1.6,5.,5.,32.])
    return values


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument('--tag', required=True)
    cli.add_argument('--evals',type=int,default=19)
    cli.add_argument('--two',action='store_true')
    args=cli.parse_args()
    if not args.tag.replace('_','').isalnum():
        cli.error('Invalid tag')
    out = ROOT/'results'/f'refine_chain7_{args.tag}.json'
    if out.exists():
        cli.error('New tag needed')
    cases=[(64,81251),(64,81255),(64,81253),(63,81252)]
    fit.init([fit.capture(j) for j in cases])
    factor = np.tile([.1,.1,6.],5)
    def offsets(v):
        return (v*factor).reshape(5,3)
    def err(v):
        x=offsets(v)
        return np.r_[residual(x,0), residual(x,1) if args.two else [], .75*v]
    solution=least_squares(err,np.zeros(15),max_nfev=args.evals,bounds=(-1.5,1.5),verbose=2)
    x=offsets(solution.x)
    metrics=[fit.trial(x,i,i==0) for i in range(len(cases))]
    print(metrics)
    with out.open('x') as f:
        json.dump(dict(cases=cases,offsets=x.tolist(),loss=solution.cost,score=metrics),f,indent=2)


if __name__ == '__main__':
    main()
