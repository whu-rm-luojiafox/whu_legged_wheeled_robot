"""Boundary checks at the original and high-rate-only rebound handoff."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import argparse
import json
import numpy as np

from check_chain7 import Candidate
from drive import ROOT
from drive6_runtime import trial_drive
from explore62 import Preview62
from support7 import BurstSupport


def one(test):
    seed, mode = test
    rng = np.random.default_rng(seed)
    mu, gas, wait = rng.uniform(.90,1.10), rng.uniform(97.,103.), int(rng.integers(42,90))
    course = '1' if mode == 'flat' else 'T'
    s = Candidate(course, seed=seed, friction=mu)
    s.driver = trial_drive(s, Preview62().model)
    p = s.p
    p.m.actuator_biasprm[6:8,0] = gas
    for _ in range(wait):
        s.tick()
    s.key('W')
    for _ in range(61):
        s.tick()
    s.key('7')
    for _ in range(20):
        assert not s.can_chain()
        s.tick()
    if mode == 'flat':
        assert not s.can_chain()
        for _ in range(13):
            s.tick()
        assert s.button.count == 1 and not s.chain_active
        return dict(seed=seed,case=mode,hops=s.button.count)
    assert s.can_chain()
    burst = s.support.from_burst
    load = s.footing.loaded*p.m.opt.timestep*1000.
    assert load >= 5.
    if mode == 'release':
        s.key('7',False)
    elif mode == 'brake':
        s.key(' ')
    elif mode == 'drop_w':
        s.key('W',False)
    elif mode == 'power':
        s.key('R')
    elif mode == 'steer':
        s.key('A')
    elif mode == 'fault':
        s.support.fault = True
    elif mode == 'no_load':
        s.support.landed = False
    elif mode == 'no_air':
        s.support.airborne = False
    elif mode == 'guard':
        s.guard = True
    assert bool(s.can_chain()) == (mode == 'commit')
    s.tick()
    assert s.button.count == (0 if mode=='power' else 2 if mode=='commit' else 1)
    if mode == 'commit':
        s.key('7',False)
        for _ in range(12):
            s.tick()
        s.key('W',False)
        for _ in range(160):
            s.tick()
        assert s.event=='BALANCED' and s.button.count==2 and not s.footing.impact
    if mode == 'power':
        assert not s.chain_active and not s.button.repeat and s.phase == 'OFF'
        assert np.max(abs(p.d.actuator_force[:6])) < 1e-8
    return dict(seed=seed, case=mode, hops=s.button.count, burst=burst, both_ms=load,
                phase=s.phase, event=s.event)


def estimator_checks():
    out=[]
    for mode in ('both','one','short','pulse_only','no_accel','stale','bad_rate','bad_accel','missed'):
        support=BurstSupport()
        support.airborne=True
        support._extending=[True,True]
        support.last_z=18.
        for i in range(15 if mode=='missed' else 16):
            z=4. if mode=='no_accel' else 18.
            if mode=='bad_accel':
                z=np.nan
            left=-2. if mode!='pulse_only' and (mode!='short' or i<7) else -.25
            if mode=='bad_rate':
                left=np.nan
            support.sample([left,0.,0.,-.25 if mode=='one' else left,0.,0.],z)
        if mode=='stale':
            support.reset()
        support.update([0.]*3,[0.,1.,0.],[0.]*6,[0.]*6,[0.,0.,18.])
        assert support.from_burst == (mode=='both') and support.landed == (mode=='both')
        assert support.fault == (mode in ('bad_rate','bad_accel'))
        out.append(dict(mode=mode,burst=support.from_burst,fault=support.fault))
    return out


if __name__ == '__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    tag=cli.parse_args().tag
    if not tag.replace('_','').isalnum():
        cli.error('Invalid tag')
    path=ROOT/'results'/f'support7_{tag}.json'
    if path.exists():
        cli.error('Use a new tag')
    modes='release brake drop_w power steer fault no_load no_air guard commit flat'.split()
    checks=estimator_checks()
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(one,[(seed,m) for seed in (81253,81255) for m in modes]))
    with path.open('x') as f:
        json.dump(dict(rows=rows, estimator=checks,
                   sha256=sha256((ROOT/'rl/end_to_end/support7.py').read_bytes()).hexdigest()),
                  f,indent=2,allow_nan=False)
    print('Passed',len(rows),'integration and',len(checks),'estimator checks')
