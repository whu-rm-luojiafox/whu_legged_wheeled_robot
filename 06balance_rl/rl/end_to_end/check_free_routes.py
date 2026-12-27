"""Off-axis and free-driving regression. Change only the initial pose before settling."""
import argparse,json
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import mujoco as mj
import numpy as np
from drive import ROOT
from live_control import Live,twin,SPAWNS
from jump_terrain import survey

def trial(case):
    name,i=case
    rng=np.random.default_rng(7300+i)
    motion=name.startswith('free')
    held=motion and 'two' in name
    v=2.2 if i%2 else 2.
    scene='T' if 'T' in name else 'F' if 'F' in name else '9'
    direction=1 if i%4<2 else -1
    mu,gas=float(rng.uniform(.92,1.08)),float(rng.uniform(98,102))
    seed=i+2133
    yaw=rng.uniform(-.030,.030)
    if motion:
        # Open approach up to 6.5 m. Test both directions, both halves.
        origin=(-4.98,-2.15,np.pi+yaw) if direction>0 else (4.98,2.15,yaw)
    else:origin=twin.SPAWN
    with patch.object(twin,'SPAWN',origin),patch.dict(SPAWNS,{'F':origin}):
        s=Live(scene,seed=seed,friction=mu)
    p=s.p
    if scene=='9':
        # The opposite edge of the 4 m test box or the right-hand face.
        if name=='side':xy,angle=(7.4,-4.95),np.pi/2+yaw
        elif motion:xy,angle=(11.5,.05),yaw
        else:
            xy,angle=(12.2 if i%4<2 else 13.1,.04),np.pi+yaw
        p.d.qpos[:2]=xy
        mj.mju_mulQuat(p.d.qpos[3:7],np.array([np.cos(angle/2),0.,0.,np.sin(angle/2)]),p.d.qpos[3:7].copy())
        mj.mj_forward(p.m,p.d)
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(42+i):s.tick()
    s.key('W')
    if v>2:s.key('SHIFT')
    n=[25,45,65,80,52,34,68,85][i%8]
    at=[2.,1.7,1.4,.98,.86,1.,1.95,1.7][i%8]
    for j in range(200):
        if (j==n if motion else survey(p).gap<=at):break
        s.tick()
    route=survey(p)
    start=p.d.time
    vx=float(p.d.qvel[:2]@p.d.xmat[p.base,[0,3]])
    s.key('7')
    if not held:s.key('7',False)
    active=False
    impulse=0
    airborne=[]
    body=face=braked=False
    peak=0.
    stopped=False
    # Count flights from actual feet, including those followed by a failed landing.
    for j in range(233):
        if not stopped:
            if (not motion and (s.phase=='PRELOAD' or s.phase=='JUMP' and s.index>=6)) or (
                  motion and ((len(airborne)==(2 if held else 1) and not active) or j>=112)):
                s.key('W',False)
                s.key('7',False)
                stopped=True
        s.tick()
        if s.footing.free>=16 and s.footing.airborne is not None and not active:
            active=True
            plane=s.launch_z if not airborne or s.button.count>len(airborne) else last_z
            impulse=s.wheel_bottom
        if active:
            impulse=max(impulse,s.wheel_bottom)
            if s.footing.touch is not None and s.footing.loaded>=1:
                active=False
                # Ignore microscopic tire bounces on top by referencing
                # each flight to its local takeoff plane.
                if impulse-plane>.08:airborne.append(round(impulse-plane,3))
        last_z=s.wheel_bottom
        body|=s.footing.impact
        face|=bool(p.monitor and p.monitor.face)
        braked|=s.stop_tick is not None
        peak=max(peak,p.tilt())
        if peak>40:break
    ok=bool(len(airborne)==(2 if held else 1) and not body and not face and peak<20 and p.tilt()<6
            and (motion or (s.event=='TOP' and p.monitor and p.monitor.ok)) and min(airborne)>.12)
    return dict(name=name,i=i,speed=round(vx,3),gap=round(route.gap,3) if np.isfinite(route.gap) else None,
        kind=route.kind,command=s.button.count,peak=round(peak,2),tilt=round(p.tilt(),2),
        flights=airborne,body=bool(body),face=face,brake=braked,part=s.footing.name,
        event=s.event,ok=ok)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--n',type=int,default=8)
    parser.add_argument('--start',type=int,default=0)
    parser.add_argument('--tag',default='active')
    opts=parser.parse_args()
    routes=['back','side','free9_two','freeT_two','freeF_one']
    with ProcessPoolExecutor(max_workers=5) as pool:
        rows=list(pool.map(trial,[(name,i) for name in routes for i in range(opts.start,opts.start+opts.n)]))
    (ROOT/f'results/free_routes_{opts.tag}.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
    for name in routes:
        group=[r for r in rows if r['name']==name]
        print(name,sum(r['ok'] for r in group),'/',len(group))
        for r in group:
            if not r['ok']:print(r)
