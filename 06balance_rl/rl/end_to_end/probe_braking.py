"""Isolated braking experiments on the original drive outputs, no GUI.

Compare nominal coast (k=0) to a fixed finite correction (k=1). Measurements
are in metres from brake onset. "rim" is the maximum forward displacement of
the foremost tire, "probe" the furthest probe reach relative to the initial
rim. The optional --steps run deliberately omits collision-triggered handoff
and posture gating. For integrated Live keyboard results see check_refusal.
"""
import argparse
import json
import numpy as np
from live_control import Live
from drive import ROOT
import road_fast


def gap(s):
    return road_fast.blocked_gap(s.p) if s.course=='F' else s.gap


def brake(s,i,k=1.,end=22):
    driver=s.driver
    if k:
        driver.speed=max(0.,driver.speed-.05*k)
    u,_=s.drive_tick()
    u += np.array([-.1,9.,-.1]*2)*k*max(0.,min(1.,(end-i)/4))
    if k and driver.speed==0 and i==end+10:
        driver.ref=s.p.d.qpos[s.p.qp[1::3]].mean()
    s.last_u=u
    s.p.advance(u)


def run(c='1',v=2.,n=143,g=None,length=.22,seed=31,k=1.,end=22,frames=135):
    s=Live(c,seed)
    p,d=s.p,s.p.d
    s.key('W')
    if v>2.1:s.key('SHIFT')
    s.op.length=length
    for j in range(400):
        if g is None:
            if j==n:break
        else:
            distance=gap(s)
            if distance is not None and distance<=g:break
        s.tick()
    else: raise RuntimeError('No obstacle detected')
    s.key('W',False)
    heading=d.xmat[p.base,[0,3]].copy()
    heading/=np.linalg.norm(heading)
    def rim():
        return np.max(d.xpos[p.wheels,:2]@heading)+.068
    x0=rim()
    d0=d.qpos[:2]@heading
    g0=gap(s) if g is not None else None
    v0=d.qvel[:2]@heading
    w0=d.qvel[p.qv[1::3]].mean()*.068
    h0=s.op.height
    ref0=s.op.speed
    probe=p.m.geom('front_probe').id
    tilt=dx=off=nose=last=0.
    for i in range(frames):
        brake(s,i,k,end)
        vel=d.qvel[:2]@heading
        tilt=max(tilt,p.tilt())
        dx=max(dx,d.qpos[:2]@heading-d0)
        off=max(off,rim()-x0)
        nose=max(nose,d.geom_xpos[probe,:2]@heading+.05-x0)
        if abs(vel)>.05:last=(i+1)*.02
    row=dict(course=c,v=v,n=j,k=k,seed=seed,height=h0,ref=ref0,at=g0,initial=v0,wheel=w0,
             peak=tilt,base=dx,rim=off,probe=nose,last=last,final=vel,
             hit=s.footing.worst,part=s.footing.name)
    return {a:round(float(b),4) if isinstance(b,(float,np.floating)) else b for a,b in row.items()}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--steps',action='store_true')
    a=parser.parse_args()
    rows=[]
    if a.steps:
        cases=[(c,v,g) for v in (2.,2.2) for c in ['F','J','9'] for g in (1.35,1.15,.95,.75,.55,.35)]
        cases += [('T',2.,g) for g in (.95,.75,.57,.51,.38)]
    else:
        cases=[('1',v,None) for v in (2.,2.2)]
    for c,v,g in cases:
        for k in ([1.] if a.steps else [0.,1.]):
            r=run(c,v,g=g,k=k)
            print(' '.join(str(r[a]) for a in ('course','v','k','n','at','initial','peak','rim','probe','final','hit','part')),flush=True)
            rows.append(r)
    suffix='_steps' if a.steps else ''
    (ROOT/f'results/probe_braking{suffix}.json').write_text(json.dumps(rows,indent=2),encoding='utf-8')


if __name__=='__main__': main()
