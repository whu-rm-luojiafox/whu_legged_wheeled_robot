"""Replay the logged re-enable and compare V4, expanded gate and V5."""
from concurrent.futures import ProcessPoolExecutor
from importlib import import_module
import argparse
import json
import numpy as np
from fit_righting5 import fixture, Impact, ROOT, RESULTS
from manual_live import ManualLive
from recovery_search import interpolate, HIPS
from tipped_recovery import POINTS, PERIODS
from righting5 import begin_deep, deep_pose


class RecoveryOnly(ManualLive):
    def enable(self):
        if not begin_deep(self):
            super().enable()


def select(name):
    if name=='v4':
        return ManualLive
    if name in ('gate','v5'):
        return RecoveryOnly
    module,cls = name.split(':')
    return getattr(import_module(module),cls)


LOG = (False,0,1.,100.)


def trial(job):
    name,case = job
    s = fixture(case,select(name))
    p,d = s.p,s.p.d
    start = round(p.tilt(),3)
    trigger = deep_pose(p)
    init = d.qpos[p.qp][HIPS]
    s.key('R')
    s.key('R',False)
    p.monitor = hit = Impact(p)
    if name=='gate' and trigger:
        s.path = interpolate(p,POINTS,PERIODS)
        s.recheck = len(s.path)+64
    n = len(s.path) if s.path is not None else 0
    rate_limit = np.max(np.abs(np.diff(np.vstack([init,s.path[:,HIPS]]),axis=0))) if n else 0.
    assert rate_limit<.1600001
    kind = s.kind
    max_gyro = max_vel = travel = 0.
    handoff = None
    ok = True
    for j in range(n+100):
        s.tick()
        cur = d.qpos[p.qp][HIPS]
        travel += np.abs(cur-init).mean()
        init = cur
        max_gyro = max(max_gyro,np.linalg.norm(d.qvel[3:6]))
        max_vel = max(max_vel,np.abs(d.qvel[p.qv[HIPS]]).max())
        if j==n-1:
            handoff = round(p.tilt(),3)
        if j>=n+70:
            ok &= s.phase=='DRIVE' and p.tilt()<6. and not s.guard and not p.other_contact()
        if s.phase=='OFF':
            ok = False
            break
    final = round(p.tilt(),3)
    speed = 0.
    if ok:
        s.key('W')
        for _ in range(30):
            s.tick()
        speed = float(p.d.qvel[:2]@p.d.xmat[p.base,[0,3]])
        if speed<.2 or p.tilt()>=7 or s.guard:
            ok = False
    return dict(controller=name,case=case,eligible=trigger,kind=kind,passed=bool(ok),
                phase=s.phase,start_deg=start,frames=n,handoff_deg=handoff,final_deg=final,
                drive_m_s=round(speed,3),slew=round(float(rate_limit),4),
                gyro_rad_s=round(float(max_gyro),3),joint_rad_s=round(float(max_vel),3),
                travel_rad=round(float(travel),3),nonwheel_peak_n=round(float(hit.peak),2),
                peak_point_n=round(float(hit.peak_point),2),peak_part=hit.part,
                peak10ms_ns=round(float(hit.impulse(p)),3),probe_n=round(float(hit.probe),2),
                nonwheel_ms=round(float(np.sum(np.array(hit.samples)>1)*p.m.opt.timestep*1e3),2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--controller',default='v5',help='module:class for integrated test')
    ap.add_argument('--workers',type=int,default=3,choices=(1,2,3))
    args = ap.parse_args()
    test = select(args.controller)
    for course in '23456':
        s = test(course)
        for _ in range(100):
            s.tick()
        assert not deep_pose(s.p)
    for frame in [0,20,89,118]:
        s = fixture(LOG,test)
        s.key('R')
        assert s.kind=='deep_side'
        for _ in range(frame):
            s.tick()
        s.key('R')
        s.tick()
        assert s.phase=='OFF' and np.all(s.p.d.actuator_force[:6]==0.)
    rng = np.random.default_rng(2138)
    holdout = [(right,t,int(rng.integers(90,111))/100,int(rng.integers(96,105)))
               for right in (False,True) for t in [7,14,18,24,32,48,62,72,81,94,112,128]]
    jobs = [(name,c) for c in [LOG,*holdout] for name in ('v4','gate',args.controller)]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(trial,jobs))
    for r in rows[:3]:
        print(r)
    summary = {}
    for name in ('v4','gate',args.controller):
        block = [r for r in rows[3:] if r['controller']==name]
        summary[name] = dict(passed=sum(r['passed'] for r in block),total=len(block),
                             selected=sum(r['kind']=='deep_side' for r in block),
                             avg_peak_n=round(float(np.mean([r['nonwheel_peak_n'] for r in block])),2),
                             max_peak_n=max(r['nonwheel_peak_n'] for r in block),
                             avg_peak10ms_ns=round(float(np.mean([r['peak10ms_ns'] for r in block])),3))
        print(name,summary[name])
    report = dict(holdout=summary,rows=rows)
    filename = 'righting5_verify.json' if args.controller=='v5' else 'righting5_integrated.json'
    (RESULTS/filename).write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    assert rows[2]['passed'] and rows[2]['kind']=='deep_side'


if __name__=='__main__':
    main()
