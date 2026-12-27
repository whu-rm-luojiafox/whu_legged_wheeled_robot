"""Derivative-free policy search for short recovery/jump maneuvers in native MuJoCo."""
from arena import *
from pathlib import Path
import json, argparse, functools, concurrent.futures

OUT=OUTPUT.parents[2]/'results'
POSE={'front':(1.5,0),'rear':(-1.5,0),'left':(0,1.57),'right':(0,-1.57),'inverted':(3.14,0)}

def classify(rot):
    x,y,z=rot[6:]
    if z>.65:return 'normal'
    if abs(y)>.6:return 'left' if y>0 else 'right'
    if z<-.75:return 'inverted'
    return 'front' if x<0 else 'rear'

@functools.lru_cache(maxsize=128)
def fallen(pose,seed,friction):
    p=world(0.,1.,friction)
    p.reset(*POSE[pose],seed=seed,drop=True)
    return p.d.qpos.copy(),p.d.qvel.copy()

def trajectory(kind,x):
    # common hip rotation, half-difference and wheel rate; mirrored on side rolls
    a=np.asarray(x).reshape(-1,3)
    n=4 if kind=='jump' else 6
    rows=np.stack([np.interp(np.arange(len(a)*n),np.arange(len(a))*n,v) for v in a.T],axis=1)
    c,h,w=rows.T
    if kind=='side':
        # final column gives differential hip rotation
        return np.stack([c+w+h,w*0,c+w-h,c-w+h,w*0,c-w-h],1)
    return np.stack([c+h,w,c-h,c+h,w,c-h],1)

def start(p,policy,signal=True):
    op=Operator(p,policy)
    op.ref=op.wheel_angle
    op.power_on_ticks=100 if signal else 0
    return op

def episode(name,pose,seed,params,friction=1.,long=False,trace=None):
    policy=net(name)
    jump=pose=='jump'
    if jump:
        p=world(0.,1.,friction)
        p.reset(seed=seed)
        op=start(p,policy,False)
        for _ in range(70):p.advance(*op.tick())
    else:
        q,v=fallen(pose,seed,friction)
        p=world(0.,1.,friction)
        mj.mj_resetDataKeyframe(p.m,p.d,0)
        p.d.qpos[:]=q
        p.d.qvel[:]=v
        p.d.time=0
        mj.mj_forward(p.m,p.d)
    rot=p.d.xmat[p.base]
    kind='jump' if jump else classify(rot)
    init_tilt=p.tilt()
    if trace is not None:trace.append(p.d.qpos.copy())
    x=params.get(kind,params.get('side') if kind in ['left','right'] else None)
    path=trajectory('side' if kind in ['left','right'] else kind,x) if x is not None else []
    if kind=='right' and len(path):path=path[:,[3,4,5,0,1,2]]
    margin=1.;peak=0.;air=0; streak=0;cost=0.; top=0;body=0;tilts=[];speeds=[];errors=[]; grounded=[]
    retry=False
    ticks=(500 if kind in ('left','right') else 320) if long else 120
    for i in range(ticks):
        if long and i==165 and kind in ('left','right') and rot[8]<.98:
            retry=True
        if retry and 165<=i<215:
            p.advance(np.zeros(6),False)
            if trace is not None:trace.append(p.d.qpos.copy())
            continue
        if retry and i==215:
            second=classify(rot)
            follow=params.get(second)
            new_path=trajectory('side' if second in ('left','right') else second,follow) if follow is not None else []
            if second=='right' and len(new_path):new_path=new_path[:,[3,4,5,0,1,2]]
            path=[None]*215+list(new_path)
        if i<len(path):
            u=path[i]
        else:
            if i==len(path):op=start(p,policy,not jump)
            if i==len(path)+100:
                op.ref=op.wheel_angle
                op.heading=op.target_heading=op.yaw
            u,_=op.tick()
        p.advance(u)
        if trace is not None:trace.append(p.d.qpos.copy())
        up=rot[8]
        alt=min(p.d.xpos[p.wheels,2])-.068
        other=p.other_contact()
        if jump:
            margin=min(margin,p.d.qpos[2]-.115-.27*abs(rot[6])-.17*abs(rot[7]))
            body+=int(other)
            streak=streak+1 if alt>.008 and not other and up>.85 else 0
            air=max(air,streak)
            if streak:peak=max(peak,alt)
            cost+=max(0.,.99-up)
        if i>=24:
            top+=float(up)+.7*(not other)+.5*min(.32,p.d.qpos[2])
        if i>=ticks-35:
            tilts.append(p.tilt())
            grounded.append(not other and all(any(w in c.geom and p.floor_id in c.geom for c in p.d.contact) for w in p.wheel_geoms))
            speeds.append(np.linalg.norm(p.d.qvel[:2]))
            errors.append(max(abs(p.d.ten_length[:2]-.25)))
    tilt=max(tilts)
    err=float(np.mean(errors))
    speed=float(np.mean(speeds))
    support=float(np.mean(grounded))
    stable=bool(tilt<8 and err<.025 and speed<.12 and support>.90)
    score=top/(ticks-24)-tilt*.009-err*2-.35*min(speed,2.)+.45*support+.6*stable
    if jump:score+=max(-1.5,min(margin,.035)*48)+min(peak,.09)*18+.04*min(air,8)-.18*cost-1.8*min(body,3)-.02*body+float(stable and not body and peak>=.03)
    return dict(pose=pose,kind=kind,seed=seed,friction=friction,initial_deg=round(init_tilt,2),retry=retry,
                tail_max_deg=round(tilt,2),tail_error_cm=round(err*100,2),tail_speed=round(speed,3),
                support=round(support,3),air_ms=air*20,clearance_cm=round(peak*100,2),body_hits=body,
                floor_margin=round(margin,4) if jump else None,stable=stable,passed=stable and (not jump or (peak>=.03 and air>=3 and body==0)),score=round(score,4))

def initial(kind):
    if kind=='jump':
        return [[.15,-.32,0],[.14,-.56,0],[.13,-.55,0],[.12,.22,0],[.12,.2,0],[.12,-.42,0],[.14,-.32,0]]
    if kind=='side':
        return [[0,.1,.7],[0,.0,1.3],[0,-.4,1.5],[.2,-.45,-.8],[.15,.1,-.25],[.15,-.32,0]]
    startrot={'front':-1.7,'rear':1.9,'inverted':2.8}[kind]
    return [[startrot*.65,.12,0],[startrot,.16,0],[startrot,.1,0],[startrot*.55,.05,0],[.15,-.08,0],[.15,-.32,0]]

def evaluate_job(job):
    name,kind,x,conditions=job
    rows=[episode(name,k,s,{kind:x},f) for k,s,f in conditions]
    return .7*np.mean([r['score'] for r in rows])+.3*min(r['score'] for r in rows),sum(r['passed'] for r in rows)

def train(pool,name,kind,iters,pop,seed):
    rng=np.random.default_rng(seed)
    mu=np.array(json.loads((OUT/"initial"/(kind+".json")).read_text())["params"] if args.refine else initial(kind))
    side=kind=='side'
    jump=kind=='jump'
    sigma=np.tile([.11 if jump else .7,.14 if jump else .28,.8 if side else 9.],(len(mu),1))
    if args.refine:sigma*=.38
    floor=sigma*.07
    lo=[-.25 if jump else -3.4,-.67,-1.9 if side else -24.]
    hi=[.5 if jump else 3.4,.26,1.9 if side else 24.]
    poses=['left','right'] if side else [kind]
    elite=mu
    for it in range(iters):
        candidates=np.clip(rng.normal(mu,sigma,(pop,*mu.shape)),lo,hi)
        candidates[0]=elite
        candidates[1]=mu
        conditions=[(p,0,1.) for p in poses]
        if it>=iters//3:conditions+=[(p,4,.9) for p in poses]
        if it>=2*iters//3:conditions+=[(p,6,1.1) for p in poses]
        scores=list(pool.map(evaluate_job,[(name,kind,x,conditions) for x in candidates]))
        order=np.argsort([v[0] for v in scores])[::-1]
        elite=candidates[order[0]]
        best=candidates[order[:max(4,pop//5)]]
        mu=.25*mu+.75*best.mean(0)
        sigma=np.maximum(floor,.3*sigma+.7*best.std(0))
        print(kind,it,round(scores[order[0]][0],3),scores[order[0]][1],len(conditions),flush=True)
        (OUT/(kind+'.json')).write_text(json.dumps(dict(name=name,kind=kind,generation=it,params=elite.tolist()),indent=2))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--refine',action='store_true')
    parser.add_argument('--model',default='policy_4000.onnx')
    parser.add_argument('--kinds',nargs='+',default=['jump','front','rear','inverted','side'])
    parser.add_argument('--iters',type=int,default=14)
    parser.add_argument('--pop',type=int,default=28)
    parser.add_argument('--workers',type=int,default=7)
    args=parser.parse_args()
    with concurrent.futures.ProcessPoolExecutor(args.workers) as pool:
        for kind in args.kinds:train(pool,args.model,kind,args.iters,args.pop,1226)
