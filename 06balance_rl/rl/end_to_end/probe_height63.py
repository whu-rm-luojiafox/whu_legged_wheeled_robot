"""V6.2 keyboard-only jump timing by selected leg length.

From rl/end_to_end run python -B probe_height63.py --tag flat --seeds 31 32 33
and python -B probe_height63.py --tag T --course T --seeds 31.
"""
import os
for var in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[var] = '1'

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from hashlib import sha256
import json

import numpy as np
from check_transition62 import Log, speed
from drive import ROOT, DT
from explore62 import Preview62


HEIGHTS = (17,20,22,26,30,34)
TIMINGS = {'rest':0, 'ramp':46, 'cruise':105, 'shift':126, 'T':61}
ADJUST = 80
IDLE = ADJUST + 12*8 + 45
END = 320
preview = lru_cache(None)(Preview62)


def measured(p):
    return [round(float(x)*100,3) for x in p.d.ten_length[:2]]


def sample(s):
    return dict(command_cm=round(s.op.length*100,3), ramp_cm=round(s.op.height*100,3),
                legs_cm=measured(s.p), vx=round(speed(s.p),4), request_v=round(s.op.speed,4),
                tilt_deg=round(float(s.p.tilt()),3))


class Observer(Log):
    """Post-step displacement along initial heading, for scoring only."""
    def __init__(self,p):
        super().__init__(p,dict(idle_ticks=0,drive_ticks=0,height_cm=0))
        self.surfaces = set(p.footing.surfaces)
        self.origin = p.d.qpos[:2].copy()
        direction = p.d.xmat[p.base,[0,3]]
        self.forward = direction / np.linalg.norm(direction)
        self.travel = [0.]

    def observe(self,p):
        super().observe(p)
        self.travel.append(float((p.d.qpos[:2]-self.origin) @ self.forward))


def score(log, action):
    # Only the offline observer sees contacts and position. The action script
    # is unchanged on a missed step, a delayed jump, a rejection or a fall.
    a = np.asarray(log.rows)
    assert len(a)==log.n*END and np.isfinite(a).all()
    load, _, z, face, body, tilt = a.T
    ms = log.dt*1000.
    def stamp(i):
        return round((int(i)+1)*ms,3) if i is not None else None
    def first(mask):
        idx = np.flatnonzero(mask)
        return int(idx[0]) if idx.size else None
    lift = touch = dual = None
    rise = 0.
    if action is not None:
        start = action * log.n
        free = (load[start:]==0) & ~face[start:].astype(bool)
        gaps = np.flatnonzero(np.diff(np.r_[0,free,0])).reshape(-1,2) + start
        for lo,hi in gaps:
            dz = float(z[lo:hi].max() - z[max(0, lo-1)])
            if (hi-lo)*log.dt >= .040 and dz > .08:
                lift, rise = lo,dz
                touch = first((np.arange(len(load))>=hi) & (load!=0))
                if touch is not None:
                    dual = first((np.arange(len(load))>=touch) & (load==3))
                break
    tail = slice(-15*log.n,None)
    return dict(lift_ms=stamp(lift), rise_cm=round(100*rise,2), touch_ms=stamp(touch),
                travel_at_action_m=round(log.travel[action*log.n],4) if action is not None else None,
                travel_at_lift_m=round(log.travel[lift+1],4) if lift is not None else None,
                both_ms=stamp(dual), first_face_ms=stamp(first(face)),
                body_ms=stamp(first(body)), body_peak_n=round(float(log.peak),2),
                body_duration_ms=round(ms*int(np.count_nonzero(body)),3),
                first_part=log.first_part, first_surface=log.first_surface,
                peak_tilt=round(float(tilt.max()),3), tail_tilt=round(float(tilt[tail].max()),3),
                tail_support=round(float((load[tail]==3).mean()),4))


def run(job):
    height,route,seed = job
    arena = 'T' if route=='T' else '1'
    s = preview().controller(arena,seed)
    p = s.p
    n = TIMINGS[route]
    key = 'X' if height > 22 else 'C'
    for k in range(IDLE+n):
        j = k-ADJUST
        if 0<=j<abs(height-22)*8 and j%8 in (0,2):
            s.key(key, j%8==0)
        if k==IDLE:
            if route=='shift': s.key('SHIFT')
            s.key('W')
        s.tick()
    at_key = sample(s)
    if abs(at_key['command_cm']-height)>.001:
        raise AssertionError((job,at_key))
    log = p.monitor = Observer(p)
    s.key('7')
    accepted = s.phase=='PRELOAD'
    refused = None if accepted else s.notice
    action = launch = mode = height_ready = None
    land = estimated = balanced = guard = cancel = unconfirmed = None
    height_wait = other_wait = 0
    tail = []
    for t in range(END):
        if t==2: s.key('7',False)
        if route=='T' and t==36:
            s.key('W',False)
        preparing = s.phase=='PRELOAD'
        if preparing:
            ready = abs(s.op.height-.22)<.002
            if ready and height_ready is None: height_ready=t*20
            before = sample(s)
        s.tick()
        if action is None and s.button.count:
            action, launch, mode = t, before, ('REST','RAMP','CRUISE')[s.mode]
            assert abs(s.jump_time-s.key_time-t*DT)<1e-6
        if preparing and s.phase=='PRELOAD':
            if ready: other_wait += 1
            else: height_wait += 1
        if s.event=='CANCELLED' and cancel is None:
            cancel = dict(at_ms=t*20, timeout=bool(s.preparing>=140),notice=s.notice)
        if land is None and s.phase=='LAND': land=t*20
        if guard is None and s.guard: guard=(t+1)*20
        if estimated is None and s.support.landed: estimated=(t+1)*20
        if balanced is None and s.event=='BALANCED': balanced=(t+1)*20
        if unconfirmed is None and s.event=='UNCONFIRMED': unconfirmed=(t+1)*20
        if t>=END-15:
            tail.append((speed(p),s.phase=='DRIVE' and s.op.enabled and not s.guard and s.drop_index<0))
    out=score(log,action)
    v,drive=np.asarray(tail).T
    expected={'rest':0.,'T':0.,'shift':2.2}.get(route,2.)
    clean=bool(accepted and s.button.count==1 and out['lift_ms'] is not None and
               out['both_ms'] is not None and balanced is not None and balanced>=out['both_ms']
               and out['body_ms'] is None and guard is None and drive.all() and
               out['tail_tilt']<=6. and out['tail_support']>=.80)
    return dict(route=route,seed=seed,requested_cm=height,drive_ticks=n,at_key=at_key,
                accepted=accepted,refused=refused,at_action=launch,mode=mode,
                action_ms=action*20 if action is not None else None, height_ready_ms=height_ready,
                height_wait_ms=height_wait*20, other_wait_ms=other_wait*20,
                cancel=cancel,land_ms=land,estimated_ms=estimated,balanced_ms=balanced,
                unconfirmed_ms=unconfirmed,guard_ms=guard,jumps=s.button.count,
                end=sample(s),event=s.event,phase=s.phase,tail_v_mae=round(float(np.abs(v-expected).mean()),4),
                clean_recovery=clean,**out)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--course',choices=('1','T'),default='1')
    parser.add_argument('--seeds',type=int,nargs='+',default=[31])
    parser.add_argument('--tag',required=True)
    a=parser.parse_args()
    if not a.tag.isalnum(): parser.error('Expected an alphanumeric tag')
    path=ROOT/f'results/probe_height63_{a.tag}.json'
    if path.exists(): raise FileExistsError(path)
    model=preview().model
    digest=sha256(model.read_bytes()).hexdigest()
    routes=['T'] if a.course=='T' else [r for r in TIMINGS if r!='T']
    jobs=[(height,route,seed) for seed in a.seeds for route in routes for height in HEIGHTS]
    # Parent and two workers. All three are limited to one CPU thread each.
    with ProcessPoolExecutor(2) as pool:
        futures={i:pool.submit(run,job) for i,job in enumerate(jobs) if i%3}
        rows=[]
        for i,job in enumerate(jobs):
            r=futures[i].result() if i%3 else run(job)
            rows.append(r)
            print(job,r['action_ms'],r['lift_ms'],r['mode'],r['body_ms'],r['balanced_ms'],r['clean_recovery'],flush=True)
    if digest!=sha256(model.read_bytes()).hexdigest():raise RuntimeError('Model changed')
    out=dict(model=str(model.relative_to(ROOT)),sha256=digest,
             procedure='Preview62. Settle for 80 ticks. Tap X or C for 2 of every 8 ticks per cm. W after 221 ticks. Shift held with W in shift only. Tap 7 for 40 ms after drive_ticks. Keep W except T releases it 720 ms after 7. Observe 6.4 s from 7.',
             timing='Times in ms from keydown. First action starts on a 20 ms boundary. Physical lift requires both wheels unloaded without face contact for >=40 ms and lower wheel rise >8 cm. Touch and both use the first subsequent upward wheel load and simultaneous bilateral load >1 N. body_ms is first nonwheel contact time.',
             criteria='clean_recovery requires accepted one launch, measured flight, dual support and subsequent BALANCED, no guard or body load, DRIVE final 300ms with max tilt <=6 deg and dual support >=80%. No claim about climbing T. Speed and restored leg height reported separately.',
             rows=rows)
    with path.open('x') as f: json.dump(out,f,indent=2,allow_nan=False)
    print(path)


if __name__=='__main__':
    main()
