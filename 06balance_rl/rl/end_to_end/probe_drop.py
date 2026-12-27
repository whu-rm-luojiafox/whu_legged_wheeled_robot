"""Native MuJoCo, reverse approach to the blue 20 cm road drop.

--live   simulate the 17:49 key sequence through Live.key. Each run starts
         on the deck, at a pose calibrated to the log. This is a reconstruction,
         not restoration of an unrecorded qpos/qvel checkpoint.
--check  compare the unselected descent prior with continuing to drive and
         an isolated brake. Neither the prior nor search runs in Live.
--brake  evaluate only the isolated brake, without the live key bindings.
--fit    refit a descent prior offline. Does not alter any selected policy.
"""
from unittest.mock import patch
import json
import numpy as np
from live_control import Live,twin
from drive import ROOT
from rolling_jump import Monitor
from rmuc2027.field import DECK_Y

def gap(p):
    return float(-DECK_Y[0]-max(p.d.xpos[p.wheels,1])-.068)

def start(case=(31,-5.51,-7.07,103.6,1.,100.,65)):
    seed,x,y,yaw,mu,gas,wait=case
    with patch.object(twin,'SPAWN',(x,y,np.radians(yaw))):
        s=Live('T',seed=seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    s.key('W')
    for i in range(1,68):
        if i==55:s.key('D')
        if i==58:s.key('D',False)
        s.tick()
    return s

def snapshot(case,threshold=.32):
    s=start(case)
    p=s.p
    for _ in range(45):
        if gap(p)<=threshold:break
        s.tick()
    else:raise RuntimeError('Did not reach road lip')
    d=p.d
    return d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy(),case[4],case[5],gap(p)

def init():
    global p,d,driver
    s=Live('F')
    p=s.p;d=p.d;driver=s.driver
    p.footing=None

def targets(x):
    return np.repeat(np.tile(np.array(x).reshape(-1,3)[:,[0,2,1]],(1,2)),2,axis=0)

def trial(x,state,debug=False,n=38):
    import mujoco as mj
    q,r,a,mu,gas,g=state
    d.qpos[:],d.qvel[:],d.qacc_warmstart[:]=q,r,a
    p.m.geom_friction[:,0]=mu
    p.m.actuator_biasprm[6:8,0]=gas
    p.envelope.update();mj.mj_forward(p.m,d)
    p.monitor=Monitor()
    path=targets(x)
    peak=cost=0.
    for j in range(n):
        if j<len(path):u=path[j]
        else:
            if j==len(path):
                driver.clear(2.,.25)
                u=None
            u=driver.step(p,(2.,0.,.22),u)
        p.advance(u)
        tilt=p.tilt()
        peak=max(peak,tilt)
        length=float(min(d.ten_length[:2]))
        velocity=float(d.qvel[:2]@d.xmat[p.base,[0,3]])
        if debug:print(j,*(round(float(f),3) for f in (gap(p),min(d.xpos[p.wheels,2])-.068,d.qpos[2],length,velocity,d.qvel[2],-d.xmat[p.base,6],d.qvel[4],d.xmat[p.base,7],*u[:3])),p.monitor.body)
        cost+=.038*tilt+.02*abs(d.qvel[4])+.14*abs(velocity-2.)+.04*abs(d.qvel[5])
        if j>14:cost+=.23*abs(d.qvel[2])+21*max(.18-length,0.)
        if p.monitor.body or tilt>27:
            if not debug:return 60+min(tilt,50)+1.3*(n-j)+cost
    return cost+.7*peak+.3*tilt+1.5*abs(velocity-2.)

def score(job):
    x,cases=job
    vals=[trial(x,c) for c in cases]
    return np.mean(vals)+.35*max(vals)

base=np.array([[.08,.61,30.],[.08,.61,30.],[-.03,.42,30.],[-.2,.63,30.],[-.2,.63,30.],[-.17,.56,30.],[-.10,.40,30.],[-.08,.32,30.],[-.08,.32,30.],[-.15,.50,30.],[-.15,.50,30.],[-.18,.52,30.]]).ravel()
case=(31,-5.51,-7.07,103.6,1.,100.,65)

def search():
    from concurrent.futures import ProcessPoolExecutor
    rng=np.random.default_rng(1751)
    path=ROOT/'results/probe_drop.json'
    x=base.copy()
    sigma=np.tile([.048,.064,2.9],len(x)//3)
    floor=.14*sigma
    with ProcessPoolExecutor(max_workers=5,initializer=init) as pool:
        states=list(pool.map(snapshot,[case,(32,-5.51,-7.06,103.6,1.02,99.,40),(33,-5.50,-7.09,102.6,.97,101.,70),(34,-5.54,-7.08,100.6,1.,100.,55)]))
        print('gaps',[j[-1] for j in states],flush=True)
        for j in range(22):
            points=x+sigma*rng.normal(size=(28,len(x)))
            points=np.clip(points,np.tile([-.35,.10,17.],len(x)//3),np.tile([.27,1.,44.],len(x)//3))
            points[0]=x
            if j:points[1:4]=elite[:3]
            group=states[:1] if j<5 else states[:2] if j<10 else states[:3] if j<14 else states
            scores=np.array(list(pool.map(score,[(pt,group) for pt in points])))
            elite=points[scores.argsort()[:6]]
            x=.15*x+.85*elite.mean(0)
            sigma=np.maximum(floor,.38*sigma+.62*elite.std(0))
            print(j,round(scores.min(),2),round(np.median(scores),2),flush=True)
            path.write_text(json.dumps(dict(parameters=elite[0].tolist(),score=scores.min(),iteration=j),indent=2))


def verify(job):
    params,case,variant,threshold=job
    s=start(case)
    p=s.p
    pose=[float(x) for x in [*p.d.qpos[:2],np.degrees(np.arctan2(p.d.xmat[p.base,3],p.d.xmat[p.base,0])),gap(p),p.d.qvel[:2]@p.d.xmat[p.base,[0,3]]]]
    n=68
    if variant=='live':
        s.key('7')
        status=s.event
        kind=s.route.kind
        peak=0.
        least=gap(p)
        highest=0.
        first_stop=None
        kept_lock=True
        for i in range(68,241):
            if i==77:s.key('7',False)
            if i==117:s.key('D')
            if i==132:s.key('D',False)
            if i==140:s.key('W',False)
            s.tick()
            peak=max(peak,p.tilt())
            least=min(least,gap(p))
            highest=max(highest,float(s.footing.worst))
            if i<140 and not s.forward_lock:kept_lock=False
            v=float(np.linalg.norm(p.d.qvel[:2]))
            if v<.05 and first_stop is None:first_stop=(i-67)*20
        ok=bool(status=='DROP' and s.button.count==0 and peak<12 and p.tilt()<5 and
               not s.footing.impact and not s.footing.name and highest==0 and least>.01
               and v<.05 and kept_lock and not s.forward_lock)
        return dict(case=case,variant=variant,ok=ok,edge=least,peak=peak,body=s.footing.name,
                    final=p.tilt(),event=status,kind=kind,start=pose,end=p.d.qpos[:3].tolist(),
                    final_gap=gap(p),final_speed=v,first_stop_ms=first_stop,
                    peak_nonwheel_n=highest,jumps=s.button.count,held_w_lock=kept_lock)
    if variant=='brake':
        from probe_braking import brake
        s.key('W',False)
        peak=0.
        least=gap(p)
        for i in range(130):
            brake(s,i)
            peak=max(peak,p.tilt())
            least=min(least,gap(p))
        ok=bool(peak<20 and p.tilt()<5 and not s.footing.impact and not s.footing.name and least>.01)
        return dict(case=case,variant=variant,ok=ok,edge=least,peak=peak,body=s.footing.name,final=p.tilt(),event=s.event,start=pose,end=p.d.qpos[:3].tolist())
    if variant=='isolated':
        while gap(p)>threshold and n<115:
            s.tick();n+=1
        if n>=115:raise RuntimeError("Did not reach road lip")
        s.short_flat(targets(params))
    initial=gap(p)
    peak=0.
    while n<=240:
        if n==117:s.key('D')
        if n==132:s.key('D',False)
        if n==140:s.key('W',False)
        s.tick()
        peak=max(peak,p.tilt())
        if peak>36:break
        n+=1
    ok=bool(peak<20 and p.tilt()<5 and not s.footing.impact and not s.footing.name and gap(p)<-.5)
    return dict(case=case,variant=variant,ok=ok,edge=initial,peak=peak,body=s.footing.name,final=p.tilt(),event=s.event,start=pose,end=p.d.qpos[:3].tolist())

def check(n,threshold=.32,variants=('isolated','old','brake')):
    from concurrent.futures import ProcessPoolExecutor
    path=ROOT/'results/probe_drop.json'
    params=json.loads(path.read_text())['parameters'] if 'isolated' in variants else None
    rng=np.random.default_rng(85219)
    cases=[case]+[(32,-5.51,-7.06,103.6,1.02,99.,40),(33,-5.50,-7.09,102.6,.97,101.,70),(34,-5.54,-7.08,100.6,1.,100.,55)]
    for i in range(n):
        cases.append((525+i,-5.51+rng.uniform(-.04,.04),-7.07+rng.uniform(-.05,.05),rng.uniform(99.,105.),rng.uniform(.9,1.1),rng.uniform(97.,103.),int(rng.integers(35,80))))
    with ProcessPoolExecutor(max_workers=4) as pool:
        jobs=[(params,c,v,threshold) for c in cases for v in variants]
        rows=list(pool.map(verify,jobs))
    for row in rows:
        print(row['case'][0],row['variant'],row['ok'],round(row['edge'],3),round(row['peak'],1),row['body'],round(row['final'],1),row['event'],flush=True)
    result = dict(rows=rows, params=params, launch_threshold=threshold if params else None,
                  matched_log='jump_1749.json', mode=list(variants),
                  pass_count=sum(r['ok'] for r in rows), count=len(rows))
    print(result['pass_count'],'/',len(rows))
    suffix='_'.join(variants) if len(variants)==1 else 'check'
    (ROOT/f'results/probe_drop_{suffix}.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    if variants==('live',) and not all(r['ok'] for r in rows):
        raise AssertionError('Road drop regression')

if __name__=='__main__':
    import argparse
    cli=argparse.ArgumentParser(description=__doc__)
    mode=cli.add_mutually_exclusive_group(required=True)
    for name in ['fit','check','live','brake']:
        mode.add_argument('--'+name,action='store_true')
    args=cli.parse_args()
    if args.check:check(8)
    elif args.live:check(24,variants=('live',))
    elif args.brake:check(24,variants=('brake',))
    elif args.fit:search()
