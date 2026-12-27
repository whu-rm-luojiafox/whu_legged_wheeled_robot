"""Native MuJoCo black-box tests of manual 7. No policy access to scoring.

The operator script chooses when to press its key. During an episode only
key edges enter Live. The contact observer runs after every physics substep,
even if a controller resets its own diagnostics on a transition.
"""
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, asdict
import argparse
import hashlib
import json
import math
import re
from unittest.mock import patch

import mujoco as mj
import numpy as np

from drive import DT, R, ROOT


@dataclass(frozen=True)
class Case:
    label: str
    course: str = '1'
    speed: float = 0.
    drive_ticks: int = 0
    hops: int = 1
    release_w: int | None = None   # control ticks after pressing 7
    side: int = 1
    gap: float | None = None      # operator cue in metres


def cases(full):
    yield Case('stand')
    yield Case('accel', speed=2., drive_ticks=36)
    yield Case('cruise', speed=2., drive_ticks=150)
    yield Case('release', speed=2.2, drive_ticks=150, release_w=6)
    yield Case('hold-still', hops=3)
    yield Case('hold-moving', speed=2., drive_ticks=150, hops=3)
    for side, label in [(1,'front'),(-1,'back')]:
        for v in (2., 2.2):
            yield Case(label, '9', v, side=side, gap=.34*v, release_w=6)
    yield Case('F-flat','F',2.,42,release_w=17)
    yield Case('F-blue','F',2.,gap=.68,side=-1,release_w=6)
    yield Case('T-first','T',2.,gap=.56,release_w=6)
    yield Case('T-pair','T',2.,gap=.56,hops=2)
    if full:
        yield Case('accel-early',speed=2.,drive_ticks=16)
        yield Case('accel-late',speed=2.2,drive_ticks=60)
        yield Case('hold-fast',speed=2.2,drive_ticks=155,hops=3)
        yield Case('release-early',speed=2.,drive_ticks=155,release_w=1)
        yield Case('release-late',speed=2.,drive_ticks=155,release_w=24)
        yield Case('front-through','9',2.,gap=.68)
        yield Case('F-red','F',2.,gap=.68,release_w=6)
        yield Case('F-blue-fast','F',2.2,gap=.34*2.2,side=-1,release_w=6)


def extra_cases():
    for key,h in [('0',6),('8',10)]:
        for v in (2.,2.2):
            yield Case(f'box-{h}',key,v,gap=.34*v,release_w=6)
    for gap in (.59,.62,.65,.68):
        yield Case('early-tap','T',2.,gap=gap,release_w=6)
        yield Case('early-hold','T',2.,gap=gap,hops=2)
    for v in (0.,2.,2.2):
        yield Case('long-hold',speed=v,drive_ticks=161 if v else 0,hops=5)


def spawn(c, seed, mu, yaw, model=None):
    from manual_live import ManualLive
    from live_control import SPAWNS
    road=c.course=='F' and c.gap is not None
    start=(5.77*c.side,.20*c.side,np.pi/2*c.side+yaw)
    with patch.dict(SPAWNS,{'F':start} if road else {}):
        s=ManualLive(c.course,seed=seed,friction=mu,manual_path=model)
    p=s.p
    if c.course in ('0','8','9'):
        # Mirror the initial condition about the box centre before settling.
        angle=yaw+(np.pi if c.side<0 else 0.)
        if c.side<0:p.d.qpos[0]=2*p.m.geom_pos[p.step_id,0]-p.d.qpos[0]
        mj.mju_mulQuat(p.d.qpos[3:7],np.array([math.cos(angle/2),0.,0.,math.sin(angle/2)]),
                       p.d.qpos[3:7].copy())
        mj.mj_forward(p.m,p.d)
        return s,0,c.side*p.m.geom_pos[p.step_id,0]-p.m.geom_size[p.step_id,0]
    if road:return s,1,5.405
    if c.course=='T':return s,0,-4.82
    return s,0,None


def speed(p):
    return float(p.d.qvel[:2]@p.d.xmat[p.base,[0,3]])


class ContactLog:
    """Count real unloaded arcs and require two loaded tires on the target."""
    def __init__(self,p,c,axis,edge):
        self.c,self.axis,self.edge=c,axis,edge
        self.surfaces=p.surfaces if p.field else {p.step_id,p.floor_id}
        self.wheels={int(g):1<<i for i,g in enumerate(p.wheel_geoms)}
        self.force=np.zeros(6)
        self.t0=p.d.time
        self.dt=p.m.opt.timestep
        self.window=deque(maxlen=round(.30/self.dt))
        self.free=0
        self.bottom=self.z(p)
        self.arcs=[]
        self.peak=self.tilt=self.body_peak=self.body_impulse=0.
        self.first_hit=self.part=self.hit_xyz=self.hit_geom=None
        self.face=False
        self.lower=self.body_ticks=self.run=self.longest=0

    @staticmethod
    def z(p):
        return float(min(p.d.xpos[p.wheels,2])-R)

    def observe(self,p):
        t=p.d.time-self.t0
        self.tilt=max(self.tilt,p.tilt())
        load=target=lower=0
        body=0.
        for i,c in enumerate(p.d.contact):
            a,b=c.geom
            if b in self.surfaces:a,b=b,a
            if a not in self.surfaces or c.dist>0.:continue
            mj.mj_contactForce(p.m,p.d,i,self.force)
            f=float(self.force[0])
            if f<=0:continue
            if b not in self.wheels:
                body+=f
                if self.hit_xyz is None:
                    self.hit_xyz=c.pos.round(5).tolist()
                    self.hit_geom=p.m.geom(a).name
                if f>self.body_peak:
                    self.body_peak=f
                    self.part=p.m.body(p.m.geom_bodyid[b]).name
                    if self.part=='base_link':
                        x=(c.pos-p.d.xpos[p.base])@p.d.xmat[p.base,[0,3,6]]
                        self.part='nose' if x>.06 else 'tail' if x<-.06 else 'belly'
                continue
            if f<=1.:continue
            u=self.c.side*c.pos[self.axis]-self.edge if self.edge is not None else None
            if abs(c.frame[2])<=.80:
                if u is not None and abs(c.frame[self.axis])>.45 and (
                       abs(u)<.06 or self.c.course=='T' and abs(u-.80)<.06):
                    self.face=True
                continue
            bit=self.wheels[b]
            load|=bit
            if u is None:
                target|=bit
            elif self.c.course=='T':
                if .02<u<.78 and .16<c.pos[2]<.21:lower|=bit
                if .95<u<2.78 and .26<c.pos[2]<.32:target|=bit
            elif self.c.course in ('0','8','9'):
                if a==p.step_id and .02<u<3.98 and c.pos[2]>p.height-.01:target|=bit
            elif .02<u<2.07 and c.pos[2]>-.01:
                target|=bit
        if body:
            if self.first_hit is None:self.first_hit=round(t,5)
            self.body_impulse+=body*self.dt
            self.body_ticks+=1
        self.run=self.run+1 if body else 0
        self.longest=max(self.longest,self.run)
        self.lower+=int(lower==3)
        if self.c.course=='T' and self.c.hops==1:target=lower
        self.window.append(int(target==3))
        z=self.z(p)
        if not load:
            self.free+=1
            self.peak=max(self.peak,z-self.bottom)
            # A flight needs an actual no-load interval and 8 cm of lift.
            # The first timestamp is the beginning of that interval.
            if self.free*self.dt>=.04 and self.peak>.08 and (
                    not self.arcs or self.arcs[-1]['touch_s'] is not None):
                self.arcs.append(dict(lift_s=round(t-(self.free-1)*self.dt,5),
                                      rise_m=0.,touch_s=None,both_s=None))
            if self.arcs and self.arcs[-1]['touch_s'] is None:
                self.arcs[-1]['rise_m']=round(self.peak,5)
        else:
            if self.arcs:
                arc=self.arcs[-1]
                if arc['touch_s'] is None:
                    arc['touch_s']=round(t,5)
                    arc['touch_xy']=p.d.qpos[:2].round(5).tolist()
                if load==3 and arc['both_s'] is None:arc['both_s']=round(t,5)
            self.free=0
            self.peak=0.
            self.bottom=z

    def result(self,p,required_speed):
        issues=[]
        if len(self.arcs)!=self.c.hops:issues.append('flight_count')
        for i,arc in enumerate(self.arcs):
            if arc['rise_m']<(.12 if i and self.c.course=='T' else .20):issues.append('low')
            if arc['both_s'] is None:issues.append('unloaded')
            elif i+1<len(self.arcs) and arc['both_s']>=self.arcs[i+1]['lift_s']:
                issues.append('early_repeat')
        if self.c.course=='T' and self.c.hops>1 and self.lower*self.dt<.01:issues.append('missed_shelf')
        if self.first_hit is not None:issues.append('body')
        if self.face:issues.append('face')
        support=sum(self.window)/self.window.maxlen
        if support<.80:issues.append('support')
        if self.tilt>25. or p.tilt()>6.:issues.append('tilt')
        if abs(speed(p)-required_speed)>(.35 if required_speed else .20):issues.append('velocity')
        return dict(ok=not issues,fail=sorted(set(issues)),arcs=self.arcs,peak_tilt=round(self.tilt,3),
                    final_tilt=round(p.tilt(),3),final_speed=round(speed(p),3),support=round(support,3),
                    shelf_ms=round(self.lower*self.dt*1000,2),face=self.face,body=self.first_hit is not None,
                    part=self.part,hit_s=self.first_hit,hit_xyz=self.hit_xyz,hit_geom=self.hit_geom,
                    body_peak_n=round(self.body_peak,2),
                    body_ns=round(self.body_impulse,4),body_ms=round(self.body_ticks*self.dt*1000,2),
                    longest_ms=round(self.longest*self.dt*1000,2))


def trial(job):
    c,i,base=job[:3]
    seed=31 if not i else base+i
    rng=np.random.default_rng(seed)
    mu,gas,wait=1.,100.,65
    yaw=jitter=0.
    if i:
        mu,gas=map(float,[rng.uniform(.90,1.10),rng.uniform(97.,103.)])
        wait=int(rng.integers(42,90))
        if c.gap is not None:jitter=float(rng.uniform(-.018,.018))
        if c.course in ('0','8','9') or c.course=='F' and c.gap:yaw=float(rng.uniform(-.022,.022))
    s,axis,edge=spawn(c,seed,mu,yaw,job[3] if len(job)>3 else None)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    if c.speed:
        s.key('W')
        if c.speed>2.:s.key('SHIFT')
    gap=None
    if c.gap is None:
        for _ in range(c.drive_ticks):s.tick()
    else:
        for _ in range(260):
            gap=float(edge-max(c.side*p.d.xpos[p.wheels,axis])-R)
            if gap<=c.gap+jitter:break
            s.tick()
        else:raise RuntimeError(f'Approach did not reach key cue for {c.label}')
    row=dict(**asdict(c),seed=seed,wait=wait,mu=mu,gas=gas,yaw_rad=yaw,jitter_m=jitter,
             actual_gap=None if gap is None else round(gap,4),press_speed=round(speed(p),4),
             press_xy=p.d.qpos[:2].round(5).tolist(),leg_m=round(float(np.mean(p.d.ten_length[:2])),4))
    score=ContactLog(p,c,axis,edge)
    substep=p.substep
    def observed():
        substep()
        score.observe(p)
    start=p.d.qpos.copy()
    s.key('7')
    row['key_phase']=s.phase
    if c.hops==1:s.key('7',False)
    else:s.key('7') # repeated GLFW PRESS, with no RELEASE
    assert np.array_equal(start,p.d.qpos)
    up=0 if c.hops==1 else None
    w_up=c.release_w
    starts=[]
    recovered=[]
    # On the 4 m test box, limit continued driving to 1.65 s after the
    # press to avoid scoring an intentional drive off the opposite edge.
    duration=1.65 if c.label=='front-through' else 3.2
    with patch.object(p,'substep',observed):
        for j in range(round((duration+4*(c.hops-1))/DT)):
            if up is None and len(score.arcs)>=c.hops:
                up=j
                s.key('7',False)
                if c.course=='T':w_up=j
            if w_up==j:s.key('W',False)
            s.tick()
            if j==0:row['first_phase']=s.phase
            if s.button.count>len(starts):starts.append(round(j*DT,4))
            if s.event=='BALANCED' and len(recovered)<len(starts):
                recovered.append(round((j+1)*DT,4))
            if score.tilt>42:break
            if up is not None and j+1>=up+round(duration/DT):break
    expected=0. if w_up is not None else c.speed
    row.update(score.result(p,expected))
    # A bounce must never pass for a commanded second jump.
    if len(starts)!=c.hops:row['fail'].append('command_count')
    if len(recovered)!=c.hops or any(t<u for t,u in zip(starts[1:],recovered)):
        row['fail'].append('recovery')
    row['ok']=not row['fail']
    row.update(starts_s=starts,balanced_s=recovered,release_7_s=None if up is None else round(up*DT,3),
               release_w_s=None if w_up is None else round(w_up*DT,3),
               elapsed=round(p.d.time-score.t0,3),event=s.event,phase=s.phase,
               commands=s.button.count,final_xy=p.d.qpos[:2].round(5).tolist())
    return row


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--quick',action='store_true',help='nominal cases only')
    parser.add_argument('--n',type=int,default=3,help='random trials per case, in addition to nominal')
    parser.add_argument('--seed',type=int,default=38618)
    parser.add_argument('--workers',type=int,default=4)
    parser.add_argument('--model',help='manual ONNX path relative to 06 root, default from rl/manual.json')
    parser.add_argument('--tag',default='active')
    parser.add_argument('--only',nargs='+',help='restrict to named test cases')
    parser.add_argument('--sweep',action='store_true',help='Key times spanning acceleration to cruise on flat ground')
    parser.add_argument('--extra',action='store_true',help='Separate height, timing and five-jump trials')
    parser.add_argument('--strict',action='store_true',help='return nonzero if any cases fail')
    args=parser.parse_args()
    if not re.fullmatch('[A-Za-z0-9_-]+',args.tag) or args.n<0 or args.workers<1:
        parser.error('Invalid tag, trial count or worker count')
    sample=list(extra_cases() if args.extra else cases(not args.quick or bool(args.only)))
    if args.sweep:
        sample=[Case('timing-'+str(v),speed=v,drive_ticks=n)
                for v in (2.,2.2) for n in range(3,124,5)]
    if args.only:
        missing=set(args.only)-{c.label for c in sample}
        if missing:parser.error(f'Unknown cases {sorted(missing)}')
        sample=[c for c in sample if c.label in args.only]
    from manual_live import selected_manual
    model=ROOT/args.model if args.model else selected_manual()
    digest=hashlib.sha256(model.read_bytes()).hexdigest()
    jobs=[(c,i,args.seed,model) for c in sample for i in range(1 if args.quick else args.n+1)]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows=list(pool.map(trial,jobs))
    summary={}
    for label in dict.fromkeys(c.label for c in sample):
        g=[r for r in rows if r['label']==label]
        fails=Counter(reason for r in g for reason in r['fail'])
        summary[label]=dict(passed=sum(r['ok'] for r in g),total=len(g),issues=dict(fails))
        print(label,summary[label]['passed'],'/',len(g),dict(fails))
    doc=dict(options=vars(args),model=str(model),sha256=digest,
             active_manifest=json.loads((ROOT/'rl/manual.json').read_text(encoding='utf8')),
             passed=sum(r['ok'] for r in rows),total=len(rows),
             body=sum(r['body'] for r in rows),face=sum(r['face'] for r in rows),
             summary=summary,rows=rows)
    path=ROOT/f'results/manual_routes_{args.tag}.json'
    path.write_text(json.dumps(doc,allow_nan=False,indent=2),encoding='utf8')
    print(path.name,doc['passed'],'/',doc['total'],'body',doc['body'],'face',doc['face'])
    if args.strict and doc['passed']<doc['total']:raise SystemExit(1)


if __name__=='__main__':main()
