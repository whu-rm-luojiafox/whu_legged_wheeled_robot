"""Offline launch prior fitting with two measured risers. Native MuJoCo, no policy resets in play."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
import mujoco as mj
from live_control import Live, impulse
from arena import Arena, spring_model, chassis
from drive import ROOT,R
import motor_limits

def stairs(xml):
    import copy
    world=xml.find('worldbody')
    step=world.find("geom[@name='step']")
    step.set('pos','2 0 .10')
    for name,x,z,w in [('crest',.875,.25,.075),('upper',2.45,.20,1.5)]:
        geom=copy.deepcopy(step)
        geom.attrib.update(name=name,pos=f'{x} 0 {z}',size=f'{w} 1 .1')
        world.append(geom)
    return xml

def plant():
    p=Arena(.2,0.,motors=motor_limits.DEFAULT)
    xml=stairs(p.motors.apply_xml(spring_model(chassis.model_xml)))
    chassis.Plant.__init__(p,.20,0.,xml=xml)
    p.qp,p.qv=p.qp[:6],p.qv[:6]
    p.envelope=motor_limits.Envelope(p,p.motors)
    p.surfaces=[p.step_id,p.floor_id,p.m.geom('upper').id,p.m.geom('crest').id]
    return p

def approach(ticks,mu=1.,seed=31,h=.22,wait=0,gas=100):
    s=Live('1',seed,friction=mu)
    s.p.m.actuator_biasprm[6:8,0]=gas
    s.op.length=h
    for _ in range(wait):s.tick()
    s.key('W')
    for _ in range(ticks):s.tick()
    p=s.p
    q=p.d.qpos.copy()
    q[0]-=max(p.d.xpos[p.wheels,0])+R
    return q,p.d.qvel.copy(),p.d.qacc_warmstart.copy(),mu,s.last_u,gas

def init(bank,prior):
    global p,states,first
    p=plant()
    states=bank
    first=prior

def reset(case,gap):
    q,v,a,mu,u,gas=states[case]
    p.d.qpos[:]=q
    p.d.qpos[0]-=gap
    p.d.qvel[:]=v
    p.d.qacc_warmstart[:]=a
    p.m.geom_friction[:,0]=mu
    p.m.actuator_biasprm[6:8,0]=gas
    p.d.ctrl[:6]=u
    p.envelope.update()
    mj.mj_forward(p.m,p.d)

def expand(x):
    c,e,w=np.asarray(x).reshape(-1,3).T
    return np.repeat(np.stack([c+e,w,c-e]*2,1),2,axis=0)

def prior():
    x=impulse('drive_moving').reshape(14,2,6).mean(1)
    c=(x[:,0]+x[:,2])/2
    e=(x[:,0]-x[:,2])/2
    c[:3]+=.15
    c[3]+=.08
    c[10:]=.12
    e[10:]=[-.46,-.42,-.40,-.38]
    return np.stack([c,e,x[:,1]],1)

class Check:
    def __init__(self):self.body=self.face=False
    def observe(self,p):
        if not p.d.ncon:return
        for c in p.d.contact:
            if c.dist>0:continue
            a,b=c.geom
            if b in p.surfaces:a,b=b,a
            if a in p.surfaces:
                if b not in p.wheel_geoms:self.body=True
                elif abs(c.frame[0])>.4:self.face=True

def trial(x,case,gap,trace=False):
    reset(case,gap)
    path=expand(x if first is None else np.concatenate([first,x]))
    p.monitor=Check()
    split=2*len(first) if first is not None else len(path)
    loss=peak=0.
    body=hit=0
    d=p.d
    t1=t2=0
    min_clear=[1.,1.]
    for j,u in enumerate(path):
        p.advance(u)
        tilt=p.tilt()
        wx=max(d.xpos[p.wheels,0])+R
        z=min(d.xpos[p.wheels,2])-R
        vx,vz,gyro=d.qvel[[0,2,4]]
        for c in d.contact:
            if c.dist>0:continue
            a,b=c.geom
            if b in p.surfaces:a,b=b,a
            if a in p.surfaces:
                if b not in p.wheel_geoms:body+=1
                elif abs(c.frame[0])>.4:hit+=1
                elif a==p.step_id:t1+=1
                elif a==p.surfaces[2]:t2+=1
        if p.monitor.body:body=max(body,1)
        if p.monitor.face:hit=max(hit,1)
        if trace:print(j,*(round(f,3) for f in (wx,z,d.ten_length[0],vx,vz,gyro,-d.xmat[p.base,6],*d.qpos[p.qp[:3:2]],*u[:3])),body,hit,t1,t2)
        if j>=split or first is None:
            if 7<=j%split<=14:loss+=2*max(0.,-d.xmat[p.base,6]*57.-3)
            peak=max(peak,tilt)
            loss+=.039*tilt+.15*max(tilt-8.,0.)+.16*abs(gyro)+.6*abs(vx-1.53)+.09*vz**2
            stage=int(j>=split)
            if -.025<wx-.8*stage<(.21 if stage else .115):
                min_clear[stage]=min(min_clear[stage],z-(.35 if stage else .20))
            if tilt>30 and not trace:
                return 180+min(loss,150)+6*(len(path)-j)+25*min(1,body)+16*min(hit,1)
    stage=int(first is not None)
    loss+=55*min(1,body)+42*min(1,hit)+.65*peak+1.35*tilt+5*abs(gyro)+10*abs(vz)
    loss+=13*abs(vx-1.53)+140*abs(d.ten_length[0]-.22)+5*abs(d.qvel[p.qv[1]]*R-vx)
    loss+=90*abs(wx-(1.13 if stage else .25))+230*max(0.,.045-min_clear[stage])
    loss+=55*(not t1)+55*(stage and not t2)+80*abs(z-(.30 if stage else .20))
    return float(loss)

def score(task):
    x,cases=task
    vals=[trial(x,*case) for case in cases]
    return np.mean(vals)+.4*max(vals)

def fit(a):
    bank=[approach(t+a.tick-64,mu,31+i,wait=wait) for i,(t,mu,wait) in enumerate([(64,1.,0),(65,.93,48),(63,1.08,50),(64,1.,48),(62,1.,36),(66,1.,40)])]
    load=lambda key:np.array(json.loads((ROOT/f'results/{key}.json').read_text())['x'])
    part=load(a.first) if a.first else None
    x=load(a.resume) if a.resume else prior()
    if not a.first:x=x[:a.split//2]
    init(bank,part)
    if a.trace:
        print(trial(x,0,a.gap,True))
        return
    rng=np.random.default_rng(727)
    std=np.tile([.105,.085,3.2],(len(x),1))*a.sigma
    floor=std*.085
    elite=x[None]
    with ProcessPoolExecutor(max_workers=8,initializer=init,initargs=(bank,part)) as pool:
        for i in range(a.iters):
            points=np.clip(x+rng.normal(size=(a.pop,*x.shape))*std,[-.32,-.75,5.],[.65,.39,40.])
            points[0]=x
            points[1:1+len(elite[:3])]=elite[:3]
            cases=[(0,.55)]
            if a.robust or i>=a.iters*.55:cases+=[(3,.545),(1+i%2,.565 if i%2 else .535)]
            if a.robust and i>=a.iters*.6:cases+=[(4,.537),(5,.558)]
            cases=[(k,gap+a.gap-.55) for k,gap in cases]
            scores=np.array(list(pool.map(score,[(pt,cases) for pt in points])))
            elite=points[scores.argsort()[:max(5,a.pop//5)]]
            x=.15*x+.85*elite.mean(0)
            std=np.maximum(floor,.39*std+.61*elite.std(0))
            print(a.tag,i,round(scores.min(),2),round(np.median(scores),2),flush=True)
            (ROOT/f'results/{a.tag}.json').write_text(json.dumps(dict(x=elite[0].tolist(),score=scores.min(),iteration=i,config=vars(a)),indent=2))

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--first')
    cli.add_argument('--split',type=int,default=26)
    cli.add_argument('--tick',type=int,default=64)
    cli.add_argument('--gap',type=float,default=.55)
    cli.add_argument('--tag',default='double1')
    cli.add_argument('--resume')
    cli.add_argument('--trace',action='store_true')
    cli.add_argument('--robust',action='store_true')
    cli.add_argument('--sigma',type=float,default=1.)
    cli.add_argument('--iters',type=int,default=26)
    cli.add_argument('--pop',type=int,default=48)
    fit(cli.parse_args())
