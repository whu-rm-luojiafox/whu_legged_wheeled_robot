"""Fit and verify a bounded launch correction to the STEP02 prior at 22 cm.

The optimizer uses only simulated snapshots. At run time add the correction to
the existing impulse, with STEP02 feedback active throughout. No range input
to the network, no changes to actuator bounds, physics or landing criteria.
"""
import json
import argparse
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import mujoco as mj
from drive import ROOT, HIPS, R as RADIUS
from step_assist import Landing
from adaptive_jump import impulse
from step_skill import StepPolicy, selected_step

def quick_prior(speed, height, params):
    u=impulse('drive_moving').copy()
    u[:,1::3]+=(speed-1.5)/RADIUS
    u[:6,HIPS]+=.059-.22*(height-.22)
    for j,(c,d,w) in enumerate(np.reshape(params,(-1,3))):
        u[j*3:j*3+3]+=np.array([c+d,w,c-d]*2)
    return u

def approach(args):
    from live_control import Live
    speed,mu,seed,gap,gas,height,*extra=args
    s=Live('9',seed,edge=extra[0] if extra else 5.4,friction=mu)
    s.p.m.actuator_biasprm[6:8,0]=gas
    s.op.length=height
    s.key('W')
    if speed>2:s.key('SHIFT')
    for i in range(250):
        if s.gap<=gap:break
        s.tick()
    assert abs(s.op.speed-speed)<.01
    return s

def snapshot(args):
    s=approach(args)
    return args,s.p.d.qpos.copy(),s.p.d.qvel.copy(),s.p.d.qacc_warmstart.copy()

def init(inputs):
    from live_control import Live
    global states,s,p,policies
    states=inputs
    s=Live('9')
    p=s.p
    policies={(v,h):StepPolicy(selected_step(),v,h) for (v,_,_,_,_,h),*rest in inputs}

def loss(params,index):
    (speed,mu,seed,gap,gas,h),q,v,a=states[index]
    p.d.qpos[:],p.d.qvel[:],p.d.qacc_warmstart[:]=q,v,a
    p.m.geom_friction[:,0]=mu
    p.m.actuator_biasprm[6:8,0]=gas
    mj.mj_forward(p.m,p.d)
    p.monitor=Landing(p,None)
    policy=policies[speed,h]
    targets=quick_prior(speed,h,params)
    cost=peak=lift=0.
    for k in range(46):
        if k<28:u=policy.command(p,k,targets[k])
        else:
            if k==28:
                s.driver.clear(speed,.25)
                u=None
            u=s.driver.step(p,(speed,0.,h),u)
        p.advance(u)
        tilt=p.tilt()
        peak=max(peak,tilt)
        if k<18:
            lift=max(lift,s.wheel_bottom)
            if k>=6 and lift<.005:cost+=.4
        cost+=.029*tilt+.02*p.d.qvel[4]**2
        if k>=13:
            cost+=.075*abs(speed-p.d.qvel[0])
        if p.monitor.body or p.monitor.face or tilt>23:
            return 30.+peak*.8+(.2*(46-k))+cost
    return float(.75*peak+cost+1.1*tilt+5*abs(p.d.qvel[0]-speed)+70*max(0.,.29-lift)+10*(not p.monitor.touched))

def evaluate(task):
    x,ids=task
    scores=[loss(x,i) for i in ids]
    return float(np.mean(scores)+.50*max(scores))

def search(dest):
    rng=np.random.default_rng(4804)
    samples=[(v,mu,seed,v*t,gas,.22) for seed,mu,gas,t in
          [(31,1.,100,.34),(993,.89,100,.326),(662,1.09,100,.35),(552,.96,98,.334),
           (664,1.05,102,.336),(781,1.,96,.325),(941,.92,104,.343),(511,1.01,100,.313)]
          for v in (2.,2.2)]
    with ProcessPoolExecutor(max_workers=4) as workers:
        states=list(workers.map(snapshot,samples))
    center=np.array([0.,0.,0.,0.,0.,0.,.21,0.,0.,0.,0.,0.,0.,0.,0.])
    std=np.array([.075,.05,1., .06,.03,1., .03,.03,1., .05,.045,1.5, .05,.045,1.5])
    limits=np.tile([.26,.17,6.],5)
    with ProcessPoolExecutor(max_workers=4,initializer=init,initargs=(states,)) as pool:
        for i in range(23):
            pts=np.clip(center+rng.normal(size=(32,len(center)))*std,-limits,limits)
            pts[0]=center
            if i:pts[1:5]=elite[:4]
            ids=[0,1] if i<4 else [0,1,2+i%2,5-i%2,6+i%2,9-i%2]
            if i>=10:ids+=list(rng.choice(range(10,16),size=3,replace=False))
            if i==22:
                ids=list(range(len(samples)))
                pts=pts[:8]
            scores=np.array(list(pool.map(evaluate,[(x,ids) for x in pts])))
            elite=pts[scores.argsort()[:7]]
            center=.15*center+.85*elite.mean(0)
            std=.32*std+.68*elite.std(0)
            row=dict(iteration=i,params=elite[0].tolist(),score=scores.min(),indices=list(map(int,ids)))
            print(i,round(row['score'],3),elite[0].round(4),flush=True)
            dest.write_text(json.dumps(row,indent=2))


def verify_trial(task):
    args,params=task
    s=approach(args)
    v,mu,seed,gap,gas,h,edge=args
    s.start_step()
    s.heights=[]
    s.targets=quick_prior(s.jump_speed,s.initial,params)
    d0=s.gap
    t0=s.p.d.time
    launch=distance=clearance=elapsed=None
    peak=0.
    for j in range(200):
        if 'W' in s.op.held and s.p.monitor.first is not None and s.p.d.time-s.p.monitor.first>=.60:
            s.key('W',False)
        s.tick()
        peak=max(peak,s.p.tilt())
        if launch is None and s.wheel_bottom>.005:
            launch=round(s.p.d.time-t0,3)
            distance=round(d0-s.gap,4)
        if clearance is None and s.gap<=0:
            clearance=round(s.wheel_bottom,4)
            elapsed=round(s.p.d.time-t0,3)
        if peak>45:break
    a=s.p.monitor
    ok=bool(a and a.ok and not a.body and not a.face and peak<25 and s.p.tilt()<6 and s.p.on_top())
    return dict(v=v,mu=mu,seed=seed,gas=gas,h=h,edge=edge,target=round(gap,3),gap=round(d0,4),
                lift_time=launch,lift_distance=distance,cross=elapsed,cross_bottom=clearance,
                body=bool(a.body),face=bool(a.face),peak_deg=round(peak,3),ok=ok)

def verify(dest):
    model=json.loads(dest.read_text())
    params=model['params']
    grid=[(1519,.93,100),(2381,1.09,100),(3912,.83,98),(4233,1.08,102),
          (7128,.97,96),(9887,1.03,104)]
    # Stagger approach origins to avoid duplicated rows due to 20 ms policy ticks.
    cases=[(v,mu,seed,v*t,gas,.22,5.4+offset) for t in (.30,.32,.34,.36)
           for offset in (0.,.019) for v in (2.,2.2) for seed,mu,gas in grid]
    with ProcessPoolExecutor(max_workers=4) as workers:
        rows=list(workers.map(verify_trial,[(case,params) for case in cases]))
    for k in range(0,len(rows),len(grid)*2):
        a=rows[k:k+len(grid)*2]
        print(round(a[0]['target']/a[0]['v'],3),sum(r['ok'] for r in a),len(a),max(r['peak_deg'] for r in a))
    (dest.parent/'quick_holdout.json').write_text(json.dumps(dict(model=model,rows=rows),indent=2))

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--verify',action='store_true')
    args=cli.parse_args()
    (verify if args.verify else search)(ROOT/'results/quick.json')
