"""Bounded tuck and rise when the stationary chassis is supported on its tail.

Native MuJoCo only. The caller checks sustained non-wheel support and cancels
the drive command first. No ground height, map position or velocity truth is
used to build this reference. Do not use this movement on hardware.
"""
import numpy as np


def path_for(p):
    """Return a 920 ms recovery starting at measured hip angles, or None."""
    x, y, z = p.d.xmat[p.base, 6:9]
    gyro = p.d.sensor('chassis_gyro').data
    q = p.d.qpos[p.qp].reshape(2, 3)
    dq = p.d.qvel[p.qv].reshape(2, 3)
    if not (.34 < x < .46 and abs(y) < .06 and z > .88
            and np.linalg.norm(gyro) < .22
            and np.max(abs(dq[:, 1])) < 2.5
            and np.max(abs(dq[:, (0, 2)])) < 1.4
            and np.all((q[:, 0] > -.90) & (q[:, 0] < -.67))
            and np.all((q[:, 2] > -.08) & (q[:, 2] < .19))
            and np.max(abs(q[0, (0, 2)] - q[1, (0, 2)])) < .12):
        return None
    prev = q.ravel().copy()
    prev[1::3] = 0.
    path = []
    # Tuck slowly with zero wheel command, then unload the chassis using
    # a small backward wheel pulse. Absolute wheel target <= 4.5 rad/s.
    for ticks, a, b, rate in [(36, -.54, 1.28, 0.), (10, -.255, .92, -18.)]:
        goal = np.array([a, 0., b] * 2)
        t = np.arange(1, ticks + 1) / ticks
        blend = t * t * (3. - 2. * t)
        u = prev + blend[:, None] * (goal - prev)
        u[:, 1::3] = (rate * blend * (1. - blend))[:, None]
        path.append(u)
        prev = goal
    return np.concatenate(path)


def _exercise(case):
    """Only the downshift timer is bypassed to recreate the historical fault."""
    from live_control import Live
    mode, n, seed, mu, gas, delay = case
    s = Live(seed=seed, friction=mu)
    p = s.p
    p.m.actuator_biasprm[6:8,0] = gas
    s.key('W')
    s.key('SHIFT')
    for _ in range(n):
        s.tick()
        assert path_for(p) is None
    s.key('SHIFT',False)
    if mode == 'legacy':
        s.downshift = -10.
    for _ in range(delay):
        s.tick()
    key = p.d.time
    s.key('7')
    s.key('7',False)
    out = dict(mode=mode,n=n,seed=seed,mu=mu,gas=gas,delay=delay)
    contact = False
    tilt = 0.
    for i in range(350):
        s.tick()
        contact |= s.footing.impact
        tilt = max(tilt,p.tilt())
        if s.phase == 'RISE':
            assert s.guard and s.tuck_attempted
            break
        if mode == 'active' and i >= 150:
            break
    if s.phase != 'RISE':
        lift = round(1000*(s.lift_time-key)) if s.lift_time is not None else None
        ok = lift is not None and not contact and s.peak>.20 and tilt<25 and p.tilt()<5 and s.phase=='DRIVE'
        return dict(**out,matched=False,peak_tilt=tilt,end=p.tilt(),guard=s.guard,
                    hit=bool(contact),lift_ms=lift,rise=s.peak,ok=bool(ok))
    x0 = p.d.qpos[0]
    start = p.tilt()
    excursion = gyro = tilt = 0.
    slip = False
    handoff = None
    for _ in range(180):
        s.tick()
        excursion=max(excursion,abs(p.d.qpos[0]-x0))
        gyro=max(gyro,np.linalg.norm(p.d.sensor('chassis_gyro').data))
        if s.phase=='DRIVE':
            if handoff is None:handoff=p.tilt()
            tilt=max(tilt,p.tilt())
            slip |= s.footing.impact
    ok = (s.phase=='DRIVE' and not s.guard and tilt<10. and p.tilt()<5.
          and not slip and not p.other_contact() and excursion<.3)
    return dict(**out,matched=True,trigger=i,start=start,handoff=handoff,excursion=excursion,
                gyro=gyro,max_drive_tilt=tilt,end=p.tilt(),ok=bool(ok))


if __name__=='__main__':
    import json
    from concurrent.futures import ProcessPoolExecutor
    from drive import ROOT
    base = [(n,seed,mu,gas,4) for n in [128,150,176,204] for seed,mu,gas in
            [(31,1.,100.),(43,.93,98.),(99,1.06,102.),(511,1.05,97.)]]
    cases = [('legacy',*x) for x in base] + [('active',*x) for x in base]
    cases += [('active',150,31,1.,100.,delay) for delay in [0,1,2,3,5,6,7,8,9,10]]
    with ProcessPoolExecutor(max_workers=5) as pool:
        data = list(pool.map(_exercise,cases))
    for mode in ['legacy','active']:
        rows = [r for r in data if r['mode']==mode]
        print(mode,'runs',len(rows),'matched',sum(r['matched'] for r in rows),
              'passed',sum(r['ok'] for r in rows))
        for row in rows:
            if not row['ok']:print(row)
    (ROOT/'results/coast_tail_live.json').write_text(json.dumps(data,indent=2,allow_nan=False))
    assert all(row['ok'] for row in data)
    assert not any(row['matched'] for row in data if row['mode']=='active')
    assert any(row['matched'] for row in data if row['mode']=='legacy')
